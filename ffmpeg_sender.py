import subprocess
import argparse

def start_sender(ip, port, latency):
    print(f"Starting SRT Sender to {ip}:{port} with latency {latency}ms")
    
    # FFmpeg command for ultra-low latency capture and encoding
    command = [
        'ffmpeg',
        '-f', 'v4l2',             # Linux webcam format
        '-i', '/dev/video0',      # the webcam device (change to /dev/video1 etc if needed)
        '-pix_fmt', 'yuv420p',    # Pixel format for compatibility
        '-c:v', 'libx264',        # Software x264 encoder (use h264_nvenc for NVIDIA GPU)
        '-preset', 'ultrafast',   # Fastest encoding
        '-tune', 'zerolatency',   # Optimize for zero latency
        '-b:v', '2M',             # Bitrate (Adjust based on network)
        '-f', 'mpegts',           # Transport stream format
        f'srt://{ip}:{port}?mode=caller&latency={latency}'
    ]
    
    try:
        subprocess.run(command)
    except FileNotFoundError:
        print("Error: FFmpeg is not installed or not in PATH.")
    except KeyboardInterrupt:
        print("\nStopped.")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="SRT Webcam Sender using FFmpeg directly")
    parser.add_argument("--ip", required=True, help="Receiver IP address")
    parser.add_argument("--port", type=int, default=9998, help="SRT Port")
    parser.add_argument("--latency", type=int, default=200, help="SRT Latency in milliseconds")
    args = parser.parse_args()
    
    start_sender(args.ip, args.port, args.latency)
