import subprocess
import argparse

def start_receiver(port, latency):
    print(f"Starting SRT Receiver on port {port} with latency {latency}ms")
    
    # FFplay command for ultra-low latency playback
    command = [
        'ffplay',
        '-fflags', 'nobuffer',    # Disable internal buffering
        '-flags', 'low_delay',    # Low delay flag
        '-strict', 'experimental',
        '-framedrop',             # Drop frames if falling behind to catch up with live stream
        f'srt://0.0.0.0:{port}?mode=listener&latency={latency}'
    ]
    
    try:
        subprocess.run(command)
    except FileNotFoundError:
        print("Error: FFplay (part of FFmpeg) is not installed or not in PATH.")
    except KeyboardInterrupt:
        print("\nStopped.")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="SRT Webcam Receiver using ffplay directly")
    parser.add_argument("--port", type=int, default=9998, help="SRT Port to listen on")
    parser.add_argument("--latency", type=int, default=200, help="SRT Latency in milliseconds")
    args = parser.parse_args()
    
    start_receiver(args.port, args.latency)
