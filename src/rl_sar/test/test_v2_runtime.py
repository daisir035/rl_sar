"""Run explicitly under xvfb-run; never attach to an existing simulator. Uses loopback UDP only."""
from pathlib import Path
import os, socket, subprocess, tempfile, time, signal
root=Path(__file__).resolve().parents[3]
binary=root/'cmake_build/bin/rl_sim_mujoco'
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
    probe.bind(('0.0.0.0', 9876))  # Refuse to test if another simulator owns the port.
with tempfile.TemporaryDirectory(prefix='rlsar-runtime-') as folder:
    log=Path(folder)/'runtime.log'
    with log.open('w') as output:
        proc=subprocess.Popen([str(binary),'0315','scene'],stdin=subprocess.PIPE,stdout=output,stderr=subprocess.STDOUT)
        try:
            deadline=time.monotonic()+10
            while 'RL_Sim start' not in log.read_text():
                assert proc.poll() is None, log.read_text()
                assert time.monotonic()<deadline, log.read_text()
                time.sleep(.05)
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
                sock.settimeout(1)
                def send(payload):
                    sock.sendto(payload.encode(),('127.0.0.1',9876))
                    return sock.recvfrom(256)[0]
                assert send('x=nan')==b'error'
                assert send('x=.5&state=locomotion')==b'ok'
                for _ in range(100):
                    assert send('x=.5&y=0&yaw=0')==b'ok'
                    time.sleep(.05)
                text=log.read_text()
                assert 'RL Controller [basic_walk] x:0.5' in text, text[-2000:]
                time.sleep(.8)
                text=log.read_text()
                assert 'RL Controller [basic_walk] x:0 y:0 yaw:0' in text[-1500:], text[-1500:]
            proc.send_signal(signal.SIGINT)
            assert proc.wait(timeout=5)==0, log.read_text()[-3000:]
            assert 'RL_Sim exit' in log.read_text()
            print('PASS: real simulator startup, early RL, UDP rejection, held velocity, 500ms loss stop, SIGINT/joined exit')
        finally:
            if proc.poll() is None:
                proc.kill(); proc.wait()
    print('Simulator exit verified without leaving a running process')
    asset_dir=root/'src/rl_sar_zoo/0315_description/mjcf'
    with tempfile.NamedTemporaryFile(mode='w',prefix='review_invalid_',suffix='.xml',dir=asset_dir) as bad:
        bad.write('<mujoco><invalid/></mujoco>'); bad.flush()
        result=subprocess.run([str(binary),'0315',Path(bad.name).stem],capture_output=True,text=True,timeout=5)
        assert result.returncode==1, result.stdout+result.stderr
        assert 'unrecognized element' in result.stdout+result.stderr, result.stdout+result.stderr
        print('PASS: invalid scene reports error and exits without a startup hang')
