#!/usr/bin/env python3
import subprocess
import re
import os

RULES_FILE = "/etc/udev/rules.d/99-camera-auto.rules"


def run(cmd):
    return subprocess.check_output(cmd, shell=True, text=True)


def list_cameras():
    cams = []
    for dev in sorted(os.listdir("/dev")):
        if dev.startswith("video"):
            cams.append(f"/dev/{dev}")
    return cams


def get_udev_info(dev):
    cmd = f"udevadm info --query=property --name={dev}"
    output = run(cmd)

    data = {}
    for line in output.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            data[k.strip()] = v.strip()

    return data


def get_kernel_path(dev):
    cmd = f"udevadm info -a -n {dev}"
    output = run(cmd)

    match = re.search(r'KERNELS=="([^"]+)"', output)
    return match.group(1) if match else None


def generate_rule(dev, name):
    info = get_udev_info(dev)

    id_path = info.get("ID_PATH")
    kernel = get_kernel_path(dev)

    rule = 'SUBSYSTEM=="video4linux", ATTR{index}=="0", '

    if id_path:
        rule += f'ENV{{ID_PATH}}=="{id_path}", '
    elif kernel:
        rule += f'KERNELS=="{kernel}", '
    else:
        print(f"[!] Could not find unique identifier for {dev}")
        return None

    rule += f'SYMLINK+="{name}"'
    return rule


def main():
    print("🔍 Detecting cameras...\n")

    cams = list_cameras()
    if not cams:
        print("No cameras found.")
        return

    rules = []

    for cam in cams:
        print(f"\nFound: {cam}")
        info = get_udev_info(cam)

        print(f"  Model : {info.get('ID_V4L_PRODUCT', 'Unknown')}")
        print(f"  Path  : {info.get('ID_PATH', 'N/A')}")

        name = input("👉 Enter name for this camera: ").strip()

        rule = generate_rule(cam, name)
        if rule:
            rules.append(rule)

    print("\nGenerated rules:\n")
    for r in rules:
        print(r)

    confirm = input("\nWrite to udev rules file? (y/n): ").lower()
    if confirm != "y":
        return

    with open("camera.rules.tmp", "w") as f:
        for r in rules:
            f.write(r + "\n")

    print("\n📁 Writing rules (requires sudo)...")
    os.system(f"sudo mv camera.rules.tmp {RULES_FILE}")

    print("🔄 Reloading udev...")
    os.system("sudo udevadm control --reload-rules")
    os.system("sudo udevadm trigger")

    print("\n✅ Done! Your cameras now have fixed names.")


if __name__ == "__main__":
    main()
