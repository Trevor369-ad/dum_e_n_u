import socket
import time

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
DEST_IP = "127.0.0.1" 
UDP_PORT = 5005
    
if __name__ == "__main__":

    print(f"[INFO] Starting Tracker. Streaming UDP to {DEST_IP}:{UDP_PORT}")

    last_send_time = 0
    SEND_RATE_HZ = 10  # 10 times a second is plenty for MoveIt
    
    while True:
        current_time = time.time()

        if (current_time - last_send_time) >= (1.0 / SEND_RATE_HZ):
            x1 = 0.15
            y1 = 0.08
            z1 = 0.025
            d1 = 0.05
            x2 = 0.10
            y2 = 0.15
            z2 = 0.025
            d2 = 0.05

            payload = [f"obj1:{x1:.4f},{y1:.4f},{z1:.4f} obj2:{x2:.4f},{y2:.4f},{z2:.4f}"]
            
            try:
                msg = "|".join(payload)
                sock.sendto(msg.encode('utf-8'), (DEST_IP, UDP_PORT))
                last_send_time = current_time 
            except Exception as e:
                print(f"UDP Send Error: {e}")