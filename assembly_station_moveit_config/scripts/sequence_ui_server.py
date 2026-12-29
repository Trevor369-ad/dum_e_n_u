#!/usr/bin/env python3
"""Web UI bridge for move_arm_sequence.

Serves web/index.html and a WebSocket (/ws) that relays:
  server -> browser   model (link geometry from /robot_description), poses (TF), scene (MoveIt planning scene),
                      config + status (from move_arm_sequence)
  browser -> server   {"cmd": "pause"} / {"cmd": "resume"}  -> std_srvs/Trigger services of move_arm_sequence

Login: when the server listens on anything other than localhost, a password is required (auth: auto).
  - set it with the SEQUENCE_UI_PASSWORD environment variable (preferred) or the 'password' parameter
  - if none is set, a random one is generated for the run and printed in the log
  - optional HTTPS: set ssl_certfile and ssl_keyfile

Needs: sudo apt install python3-aiohttp
"""
import asyncio
import hashlib
import hmac
import json
import os
import secrets
import socket
import ssl
import threading
import time
import urllib.parse
import xml.etree.ElementTree as ET
from html import escape

import rclpy
from aiohttp import WSMsgType, web
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

COOKIE = 'seq_ui_session'

LOGIN_HTML = """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Sign in</title>
<style>
 html,body{height:100%;margin:0;background:#14181d;color:#d7dde4;font:14px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif}
 body{display:flex;align-items:center;justify-content:center}
 form{background:#1b2027;border:1px solid #2a323c;border-radius:10px;padding:22px;width:min(92vw,340px)}
 h1{font-size:16px;margin:0 0 14px}
 input{width:100%;box-sizing:border-box;padding:11px;border-radius:6px;border:1px solid #2a323c;background:#14181d;
       color:inherit;font:inherit}
 button{width:100%;margin-top:12px;padding:11px;border-radius:6px;border:1px solid #2d7d5a;background:#1f4a37;
        color:#d7dde4;font:inherit;font-weight:600;cursor:pointer}
 .err{margin-top:10px;color:#ff9b9b;min-height:1.2em}
</style></head><body>
<form method="post" action="/login"><h1>Dual-arm sequence</h1>
<input type="password" name="password" placeholder="Password" autofocus autocomplete="current-password">
<button type="submit">Sign in</button><div class="err">__ERROR__</div></form></body></html>"""


# ----------------------------------------------------------------------------- URDF -> visuals
def mesh_url(filename):
    """package://pkg/path -> /pkg/pkg/path (served by this server)."""
    if filename.startswith('package://'):
        pkg, _, tail = filename[len('package://'):].partition('/')
        return '/pkg/%s/%s' % (urllib.parse.quote(pkg), urllib.parse.quote(tail))
    return None


def floats(text, default):
    try:
        return [float(x) for x in (text or '').split()] or default
    except ValueError:
        return default


def parse_urdf(xml_text):
    """Returns {link_name: [visual, ...]} with everything the browser needs to draw each link."""
    root = ET.fromstring(xml_text)
    materials = {}
    for m in root.findall('material'):
        c = m.find('color')
        if c is not None and m.get('name'):
            materials[m.get('name')] = floats(c.get('rgba'), [0.6, 0.65, 0.7, 1.0])

    links = {}
    for link in root.findall('link'):
        visuals = []
        for v in link.findall('visual'):
            geom = v.find('geometry')
            if geom is None or len(geom) == 0:
                continue
            g = geom[0]
            origin = v.find('origin')
            xyz = floats(origin.get('xyz'), [0, 0, 0]) if origin is not None else [0, 0, 0]
            rpy = floats(origin.get('rpy'), [0, 0, 0]) if origin is not None else [0, 0, 0]

            color = None
            mat = v.find('material')
            if mat is not None:
                c = mat.find('color')
                if c is not None:
                    color = floats(c.get('rgba'), None)
                elif mat.get('name') in materials:
                    color = materials[mat.get('name')]

            item = {'xyz': xyz, 'rpy': rpy, 'color': color}
            if g.tag == 'mesh':
                url = mesh_url(g.get('filename', ''))
                if not url:
                    continue
                item.update(shape='mesh', url=url,
                            ext=os.path.splitext(g.get('filename'))[1].lower().lstrip('.'),
                            scale=floats(g.get('scale'), [1, 1, 1]))
            elif g.tag == 'box':
                item.update(shape='box', size=floats(g.get('size'), [0.05, 0.05, 0.05]))
            elif g.tag == 'cylinder':
                item.update(shape='cylinder', radius=float(g.get('radius', 0.02)), length=float(g.get('length', 0.1)))
            elif g.tag == 'sphere':
                item.update(shape='sphere', radius=float(g.get('radius', 0.02)))
            else:
                continue
            visuals.append(item)
        if visuals:
            links[link.get('name')] = visuals
    return links


# ----------------------------------------------------------------------------- planning scene -> json
def pose_list(p):
    return [p.position.x, p.position.y, p.position.z,
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]


def collision_object_json(co, attached_to=None):
    shapes = []
    for prim, pose in zip(co.primitives, co.primitive_poses):
        shapes.append({'type': int(prim.type), 'dims': list(prim.dimensions), 'pose': pose_list(pose)})
    return {
        'id': co.id,
        'frame': attached_to or co.header.frame_id,
        'attached': attached_to,
        'pose': pose_list(co.pose),
        'shapes': shapes,
        'skipped': len(co.meshes) + len(co.planes),  # meshes / planes are not drawn yet
    }


def scene_json(scene):
    objs = [collision_object_json(co) for co in scene.world.collision_objects]
    for aco in scene.robot_state.attached_collision_objects:
        objs.append(collision_object_json(aco.object, attached_to=aco.link_name))
    return json.dumps({'type': 'scene', 'objects': objs})


# ----------------------------------------------------------------------------- helpers
def lan_ips():
    """Addresses other machines can use to reach this one (best effort, works offline)."""
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.255.255.255', 1))  # UDP connect sends nothing, it only picks the outgoing interface
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            if not ip.startswith('127.'):
                ips.add(ip)
    except OSError:
        pass
    return sorted(ips)


def same_origin(request):
    """Refuse requests started by pages from other sites (the buttons control a robot)."""
    origin = request.headers.get('Origin')
    return not origin or urllib.parse.urlparse(origin).netloc == request.headers.get('Host')


# ----------------------------------------------------------------------------- ROS node
class Bridge(Node):
    def __init__(self):
        super().__init__('sequence_ui_server')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.declare_parameter('package', 'assembly_station_moveit_config')  # package that holds web/
        self.declare_parameter('web_dir', '')
        self.declare_parameter('prefix', '/move_arm_sequence')
        self.declare_parameter('fixed_frame', 'world')
        self.declare_parameter('pose_rate_hz', 20.0)
        # login
        self.declare_parameter('auth', 'auto')          # auto = on unless host is localhost | on | off
        self.declare_parameter('password', 'enu')          # prefer the SEQUENCE_UI_PASSWORD environment variable
        self.declare_parameter('session_hours', 12.0)
        # https (optional)
        self.declare_parameter('ssl_certfile', '')
        self.declare_parameter('ssl_keyfile', '')

        self.fixed = self.get_parameter('fixed_frame').value
        prefix = self.get_parameter('prefix').value

        self.loop = None
        self.ws_clients = set()
        self.cache = {}          # kind -> last json string, replayed to new browsers
        self.link_names = []
        self.last_scene = ''

        self.auth_enabled = False
        self.tls = False
        self.sessions = {}       # token -> expiry (unix time); only touched from the asyncio thread
        self.failures = {}       # client ip -> (consecutive failures, locked until)
        self.session_seconds = 12 * 3600.0
        self.pw_digest = b''

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self.on_urdf, latched)
        self.create_subscription(String, prefix + '/status', lambda m: self.push('status', m.data), latched)
        self.create_subscription(String, prefix + '/config', lambda m: self.push('config', m.data), latched)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pause_cli = self.create_client(Trigger, prefix + '/pause')
        self.resume_cli = self.create_client(Trigger, prefix + '/resume')
        self.scene_cli = self.create_client(GetPlanningScene, '/get_planning_scene')

        self.create_timer(1.0 / float(self.get_parameter('pose_rate_hz').value), self.on_pose_timer)
        self.create_timer(1.0, self.poll_scene)

    # -- thread bridge
    def push(self, kind, payload):
        self.cache[kind] = payload
        if self.loop is not None:
            asyncio.run_coroutine_threadsafe(self._broadcast(payload), self.loop)

    async def _broadcast(self, payload):
        for ws in list(self.ws_clients):
            try:
                await ws.send_str(payload)
            except Exception:
                self.ws_clients.discard(ws)

    # -- ROS callbacks
    def on_urdf(self, msg):
        try:
            links = parse_urdf(msg.data)
        except ET.ParseError as e:
            self.get_logger().error('Could not parse robot_description: %s' % e)
            return
        self.link_names = list(links.keys())
        self.get_logger().info('robot model: %d links with visuals' % len(links))
        self.push('model', json.dumps({'type': 'model', 'fixed_frame': self.fixed, 'links': links}))

    def on_pose_timer(self):
        if not self.link_names or not self.ws_clients:
            return
        poses = {}
        for name in self.link_names:
            try:
                t = self.tf_buffer.lookup_transform(self.fixed, name, Time()).transform
            except Exception:
                continue
            poses[name] = [t.translation.x, t.translation.y, t.translation.z,
                           t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]
        if poses:
            self.push('poses', json.dumps({'type': 'poses', 'poses': poses}))

    def poll_scene(self):
        if not self.scene_cli.service_is_ready():
            return
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                     PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        fut = self.scene_cli.call_async(req)
        fut.add_done_callback(self.on_scene)

    def on_scene(self, fut):
        try:
            res = fut.result()
        except Exception as e:  # service died mid call
            self.get_logger().warn('get_planning_scene failed: %s' % e)
            return
        js = scene_json(res.scene)
        if js != self.last_scene:          # only forward changes
            self.last_scene = js
            self.push('scene', js)

    # -- login
    def setup_auth(self, host, tls):
        mode = str(self.get_parameter('auth').value).lower()
        loopback = host in ('127.0.0.1', 'localhost', '::1')
        self.auth_enabled = (mode == 'on') or (mode == 'auto' and not loopback)
        self.tls = tls
        self.session_seconds = float(self.get_parameter('session_hours').value) * 3600.0
        if not self.auth_enabled:
            if not loopback:
                self.get_logger().warn("auth is OFF while listening on '%s': anyone who can reach the port can "
                                       "pause/resume the robot" % host)
            return

        pw = os.environ.get('SEQUENCE_UI_PASSWORD') or str(self.get_parameter('password').value)
        generated = not pw
        if generated:
            pw = secrets.token_urlsafe(9)
        self.pw_digest = hashlib.sha256(pw.encode('utf-8')).digest()
        self.get_logger().info('login required (sessions last %.0f h)' % (self.session_seconds / 3600.0))
        if generated:
            self.get_logger().warn('No password configured, generated one for this run: %s' % pw)
            self.get_logger().warn('Set SEQUENCE_UI_PASSWORD (or the password parameter) to choose your own.')
        if not tls and not loopback:
            self.get_logger().warn('Traffic is plain HTTP: the password and session cookie can be read by anyone '
                                   'on the network. For encryption set ssl_certfile and ssl_keyfile.')

    def check_password(self, pw):
        digest = hashlib.sha256(pw.encode('utf-8')).digest()
        return hmac.compare_digest(digest, self.pw_digest)

    def lock_remaining(self, ip):
        _, until = self.failures.get(ip, (0, 0.0))
        return max(0.0, until - time.time())

    def note_failure(self, ip):
        if len(self.failures) > 1000:
            self.failures.clear()
        n = self.failures.get(ip, (0, 0.0))[0] + 1
        until = time.time() + min(900.0, 30.0 * 2 ** (n - 5)) if n >= 5 else 0.0
        self.failures[ip] = (n, until)

    def new_session(self):
        now = time.time()
        for tok in [t for t, exp in self.sessions.items() if exp < now]:
            del self.sessions[tok]
        token = secrets.token_urlsafe(32)
        self.sessions[token] = now + self.session_seconds
        return token

    def session_ok(self, request):
        tok = request.cookies.get(COOKIE)
        exp = self.sessions.get(tok) if tok else None
        if exp is None:
            return False
        if exp < time.time():
            self.sessions.pop(tok, None)
            return False
        return True

    def auth_middleware(self):
        @web.middleware
        async def mw(request, handler):
            if not self.auth_enabled or request.path == '/login' or self.session_ok(request):
                return await handler(request)
            if request.path == '/' or 'text/html' in request.headers.get('Accept', ''):
                raise web.HTTPFound('/login')
            raise web.HTTPUnauthorized(text='login required')
        return mw

    def login_response(self, message, status=200):
        return web.Response(text=LOGIN_HTML.replace('__ERROR__', escape(message)), content_type='text/html',
                            status=status)

    async def login_page(self, request):
        if not self.auth_enabled:
            raise web.HTTPFound('/')
        return self.login_response('')

    async def login_post(self, request):
        if not self.auth_enabled:
            raise web.HTTPFound('/')
        if not same_origin(request):
            return web.Response(status=403, text='cross-origin request refused')
        ip = request.remote or '?'
        wait = self.lock_remaining(ip)
        if wait > 0:
            return self.login_response('Too many attempts. Try again in %d s.' % int(wait + 1), 429)
        form = await request.post()
        if self.check_password(str(form.get('password', ''))):
            self.failures.pop(ip, None)
            resp = web.Response(status=303, headers={'Location': '/'})
            resp.set_cookie(COOKIE, self.new_session(), max_age=int(self.session_seconds), httponly=True,
                            samesite='Strict', secure=self.tls)
            self.get_logger().info('login from %s' % ip)
            return resp
        self.note_failure(ip)
        self.get_logger().warn('failed login from %s' % ip)
        await asyncio.sleep(0.6)  # slows down guessing
        return self.login_response('Wrong password.', 401)

    async def logout_post(self, request):
        if not same_origin(request):
            return web.Response(status=403, text='cross-origin request refused')
        self.sessions.pop(request.cookies.get(COOKIE), None)
        resp = web.Response(status=204)
        resp.del_cookie(COOKIE)
        return resp

    async def whoami(self, request):
        return web.json_response({'auth': self.auth_enabled})

    # -- web handlers
    async def call_trigger(self, client):
        if not client.service_is_ready():
            return False, 'service not available (is move_arm_sequence running?)'
        fut = client.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > 3.0:
                return False, 'service call timed out'
            await asyncio.sleep(0.02)
        res = fut.result()
        return res.success, res.message

    async def handle_cmd(self, ws, text):
        try:
            cmd = json.loads(text).get('cmd')
        except (ValueError, AttributeError):
            return
        if cmd not in ('pause', 'resume'):
            return
        ok, message = await self.call_trigger(self.pause_cli if cmd == 'pause' else self.resume_cli)
        await ws.send_str(json.dumps({'type': 'ack', 'cmd': cmd, 'ok': ok, 'message': message}))

    async def ws_handler(self, request):
        if not same_origin(request):
            return web.Response(status=403, text='cross-origin websocket refused')
        ws = web.WebSocketResponse(heartbeat=20)
        await ws.prepare(request)
        self.ws_clients.add(ws)
        for kind in ('model', 'config', 'scene', 'status', 'poses'):
            if kind in self.cache:
                await ws.send_str(self.cache[kind])
        try:
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    await self.handle_cmd(ws, msg.data)
        finally:
            self.ws_clients.discard(ws)
        return ws

    async def mesh_handler(self, request):
        pkg = request.match_info['pkg']
        tail = request.match_info['tail']
        try:
            share = os.path.normpath(get_package_share_directory(pkg))
        except PackageNotFoundError:
            self.get_logger().warn("mesh 404: package '%s' not found (is it installed / sourced?)" % pkg)
            raise web.HTTPNotFound()
        # normpath (not realpath): with --symlink-install the files are symlinks into src/, and resolving
        # them would look like an escape from the share directory.
        path = os.path.normpath(os.path.join(share, tail))
        if not path.startswith(share + os.sep):
            self.get_logger().warn("mesh 404: '%s' is outside the share directory of '%s'" % (tail, pkg))
            raise web.HTTPNotFound()
        if not os.path.isfile(path):
            self.get_logger().warn("mesh 404: file not found: %s (not installed to share/%s?)" % (path, pkg))
            raise web.HTTPNotFound()
        return web.FileResponse(path)


def build_app(node, web_dir):
    async def index(_request):
        return web.FileResponse(os.path.join(web_dir, 'index.html'))

    app = web.Application(middlewares=[node.auth_middleware()])
    app.router.add_get('/', index)
    app.router.add_get('/login', node.login_page)
    app.router.add_post('/login', node.login_post)
    app.router.add_post('/logout', node.logout_post)
    app.router.add_get('/whoami', node.whoami)
    app.router.add_get('/ws', node.ws_handler)
    app.router.add_get('/pkg/{pkg}/{tail:.*}', node.mesh_handler)
    app.router.add_static('/static/', web_dir, follow_symlinks=True)
    return app


def main():
    rclpy.init()
    node = Bridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    web_dir = node.get_parameter('web_dir').value
    if not web_dir:
        try:
            web_dir = os.path.join(get_package_share_directory(node.get_parameter('package').value), 'web')
        except PackageNotFoundError:
            web_dir = ''
    if not web_dir or not os.path.isfile(os.path.join(web_dir, 'index.html')):
        node.get_logger().error("index.html not found (looked in '%s'). Install web/ into the package share, or set "
                                "the web_dir parameter." % web_dir)
        rclpy.shutdown()
        return

    host, port = node.get_parameter('host').value, int(node.get_parameter('port').value)
    cert, key = node.get_parameter('ssl_certfile').value, node.get_parameter('ssl_keyfile').value
    ssl_ctx = None
    if cert and key:
        try:
            ssl_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ssl_ctx.load_cert_chain(cert, key)
        except (OSError, ssl.SSLError) as e:
            node.get_logger().error('Could not load the TLS certificate/key: %s' % e)
            rclpy.shutdown()
            return
    elif cert or key:
        node.get_logger().warn('ssl_certfile and ssl_keyfile must both be set; starting without HTTPS')
    scheme = 'https' if ssl_ctx else 'http'

    node.setup_auth(host, ssl_ctx is not None)
    app = build_app(node, web_dir)

    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    node.loop = loop
    runner = web.AppRunner(app)
    loop.run_until_complete(runner.setup())
    loop.run_until_complete(web.TCPSite(runner, host, port, ssl_context=ssl_ctx).start())

    if host in ('0.0.0.0', '::'):
        node.get_logger().info('UI listening on all interfaces, port %d' % port)
        node.get_logger().info('  open  %s://localhost:%d  (on this machine)' % (scheme, port))
        for ip in lan_ips():
            node.get_logger().info('  open  %s://%s:%d  (from another machine on the network)' % (scheme, ip, port))
    else:
        node.get_logger().info('UI at %s://%s:%d' % (scheme, host, port))
    try:
        loop.run_forever()
    except KeyboardInterrupt:
        pass
    finally:
        loop.run_until_complete(runner.cleanup())
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()