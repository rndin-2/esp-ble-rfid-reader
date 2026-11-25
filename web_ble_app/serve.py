#!/usr/bin/env python3
"""
Simple HTTP Server for ESP32-S3 Web Bluetooth Application
Web Bluetooth requires a Secure Context (https:// or http://localhost).
"""

import http.server
import socketserver
import webbrowser
import os
import sys

PORT = 8000
DIRECTORY = os.path.dirname(os.path.abspath(__file__))

class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIRECTORY, **kwargs)

def main():
    os.chdir(DIRECTORY)
    url = f"http://localhost:{PORT}"
    
    # Allow port reuse immediately
    socketserver.TCPServer.allow_reuse_address = True
    
    with socketserver.TCPServer(("", PORT), Handler) as httpd:
        print("=" * 70)
        print(" ESP32-S3 RFID Web Bluetooth Application")
        print("=" * 70)
        print(f" Serving at: {url}")
        print(" Web Bluetooth requires Chrome, Edge, or Opera on http://localhost.")
        print(" Press Ctrl+C to stop the server.")
        print("=" * 70)
        
        try:
            webbrowser.open(url)
        except Exception:
            pass
            
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nShutting down server.")
            httpd.server_close()

if __name__ == "__main__":
    main()
