"""HTTP validation and UDP acknowledgement, using an isolated loopback socket."""
import socket
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import udp_remote_bridge as bridge

client = bridge.app.test_client()
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
    receiver.bind(('127.0.0.1', 0))
    receiver.settimeout(.1)
    bridge.UDP_HOST, bridge.UDP_PORT = receiver.getsockname()
    for fields in ({'x': 'nan'}, {'yaw': 'inf'}, {'x': '0&state=locomotion'}, {'state': 'typo'}):
        response = client.post('/cmd', data=fields)
        assert response.status_code == 400, (fields, response.status_code)
        try:
            receiver.recvfrom(256)
        except socket.timeout:
            pass
        else:
            raise AssertionError('Invalid HTTP input reached UDP')
    received = []
    def reply():
        payload, address = receiver.recvfrom(256)
        received.append(payload.decode())
        receiver.sendto(b'ok', address)
    worker = threading.Thread(target=reply)
    worker.start()
    response = client.post('/cmd', data={'x': '.5', 'y': '-.2', 'yaw': '0', 'state': 'getup'})
    worker.join()
    assert response.status_code == 200 and response.json['udp_response'] == 'ok'
    assert received == ['state=getup&x=0.5&y=-0.2&yaw=0.0']
print('HTTP command validation and loopback UDP acknowledgement passed')
