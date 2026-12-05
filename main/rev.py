import socket

HOST = "0.0.0.0"  # Listens on all available network interfaces (your local IP)
PORT = 5005

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
    server.bind((HOST, PORT))
    server.listen()
    print(f"TCP Server listening on {HOST}:{PORT}...")

    while True:
        conn, addr = server.accept()
        with conn:
            print(f"Connected by {addr}")
            while True:
                data = conn.recv(1024)
                if not data:
                    break
                print(f"Received: {data.decode('utf-8', errors='replace')}")
