from http.server import BaseHTTPRequestHandler, HTTPServer
import json

HOST = "0.0.0.0"
PORT = 5001

class RobotHandler(BaseHTTPRequestHandler):

    def do_POST(self):

        content_length = int(self.headers['Content-Length'])
        body = self.rfile.read(content_length)

        data = json.loads(body)

        print("===== HTTP Request =====")
        print(data)
        print("========================")

        response = {
            "status": "OK",
            "message": "Robot Pi received data"
        }

        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()

        self.wfile.write(json.dumps(response).encode())

server = HTTPServer((HOST, PORT), RobotHandler)

print(f"HTTP Server Start : {HOST}:{PORT}")

server.serve_forever()
