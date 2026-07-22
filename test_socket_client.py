import socket

s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.connect(("192.168.2.13", 5000))  # Replace with Server IP

data = s.recv(1024)
print(f"Received: {data.decode()}")
s.close()
