"""Shared SSH/Docker helpers used by run_svo, run_vinsmono, run_openvins."""

import os
import subprocess
import sys
import tarfile
import time
from pathlib import Path

import paramiko


def ssh_connect(host: str, user: str) -> paramiko.SSHClient:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    print(f"Connecting to {user}@{host} ...")
    client.connect(host, username=user, timeout=30)
    print("Connected.\n")
    return client


def run_ssh(client: paramiko.SSHClient, cmd: str, print_output: bool = True) -> str:
    _, stdout, stderr = client.exec_command(cmd)
    out = stdout.read().decode().strip()
    err = stderr.read().decode().strip()
    if print_output and out:
        print(out)
    if err:
        print(f"[stderr] {err}")
    return out


def sftp_push_dir(client: paramiko.SSHClient, local_dir: str, remote_dir: str):
    """Upload all files in local_dir to remote_dir on Pi via SFTP."""
    run_ssh(client, f"mkdir -p {remote_dir}", print_output=False)
    local_path = Path(local_dir)
    with client.open_sftp() as sftp:
        for f in sorted(local_path.iterdir()):
            if f.is_file():
                sftp.put(str(f), f"{remote_dir}/{f.name}")
    print(f"  Config uploaded to {remote_dir}  ({sum(1 for f in local_path.iterdir() if f.is_file())} files)")


def sftp_pull(client: paramiko.SSHClient, remote: str, local: str):
    """Copy a single file from Pi to local PC via SFTP."""
    local_path = Path(local)
    local_path.parent.mkdir(parents=True, exist_ok=True)
    print(f"\n--- Copying result from Pi ---")
    print(f"  {remote}")
    print(f"  -> {local_path}")
    try:
        with client.open_sftp() as sftp:
            sftp.get(remote, str(local_path))
        print(f"  OK  ({local_path.stat().st_size // 1024} KB)")
    except Exception as e:
        print(f"  [warning] SFTP copy failed: {e}")
        print(f"  Bag remains on Pi at: {remote}")


def sftp_pull_folder(client: paramiko.SSHClient, remote_folder: str, local_folder: str):
    """Tar a folder on Pi, SFTP the archive, extract locally."""
    folder_name = remote_folder.rstrip("/").split("/")[-1]
    parent      = "/".join(remote_folder.rstrip("/").split("/")[:-1])
    tmp_tar     = f"/tmp/{folder_name}_{os.getpid()}.tar.gz"
    local_path  = Path(local_folder)
    local_tar   = local_path.parent / f"{folder_name}_tmp.tar.gz"

    print(f"\n--- Copying result folder from Pi ---")
    print(f"  {remote_folder}")
    print(f"  -> {local_path}")
    try:
        run_ssh(client, f"tar -czf {tmp_tar} -C {parent} {folder_name}", print_output=False)
        local_path.parent.mkdir(parents=True, exist_ok=True)
        with client.open_sftp() as sftp:
            sftp.get(tmp_tar, str(local_tar))
        with tarfile.open(local_tar) as tf:
            tf.extractall(str(local_path.parent))
        local_tar.unlink()
        run_ssh(client, f"rm -f {tmp_tar}", print_output=False)
        print(f"  OK  -> {local_path}")
    except Exception as e:
        print(f"  [warning] SFTP copy failed: {e}")
        print(f"  Folder remains on Pi at: {remote_folder}")


def find_usb(client: paramiko.SSHClient, default: str = "/mnt/usb") -> str:
    out = run_ssh(client, "lsblk -o MOUNTPOINT -nr | grep -E '/mnt|/media' | head -1", print_output=False)
    if out:
        print(f"USB found at: {out}")
        return out
    print(f"Could not auto-detect USB, using default: {default}")
    return default


def run_local(docker_argv: list, inner_script: str, max_time: int = 0, binary: bool = False) -> int:
    """Run docker locally via subprocess, streaming output.

    binary=True: write raw bytes to sys.stdout.buffer (needed for OpenVINS ROS2 output).
    """
    timeout_prefix = ["timeout", str(max_time)] if max_time else []
    cmd = docker_argv + timeout_prefix + ["bash", "-c", inner_script]
    env = os.environ.copy()
    env["MSYS_NO_PATHCONV"] = "1"
    if binary:
        env["PYTHONIOENCODING"] = "utf-8"
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
    try:
        for line in proc.stdout:
            if binary:
                sys.stdout.buffer.write(line)
                sys.stdout.buffer.flush()
            else:
                print(line.decode(errors="replace"), end="", flush=True)
    except KeyboardInterrupt:
        print("\n[interrupted] Stopping ...")
        proc.terminate()
    proc.wait()
    return proc.returncode


def ensure_usb_mounted(client: paramiko.SSHClient, mount_point: str = "/mnt/usb") -> None:
    """If mount_point is not mounted on the Pi, mount it via ntfs-3g."""
    status = run_ssh(client,
        f"mountpoint -q {mount_point} && echo mounted || echo not_mounted",
        print_output=False)
    if status == "mounted":
        print(f"USB: {mount_point} already mounted")
        return
    print(f"USB: {mount_point} not mounted — mounting ...")
    run_ssh(client, f"sudo mount -t ntfs-3g /dev/sda1 {mount_point} -o uid=1000,gid=1000")
    ok = run_ssh(client,
        f"mountpoint -q {mount_point} && echo mounted || echo failed",
        print_output=False)
    if ok != "mounted":
        print(f"[error] Failed to mount {mount_point} — aborting")
        client.close()
        sys.exit(1)
    print(f"USB: {mount_point} mounted OK")


def stream_ssh_channel(client: paramiko.SSHClient, cmd: str) -> int:
    """Run cmd on remote via SSH channel, stream output to stdout, return exit code."""
    transport = client.get_transport()
    channel   = transport.open_session()
    channel.set_combine_stderr(True)
    channel.exec_command(cmd)
    try:
        while True:
            if channel.recv_ready():
                print(channel.recv(4096).decode(errors="replace"), end="", flush=True)
            if channel.exit_status_ready():
                while channel.recv_ready():
                    print(channel.recv(4096).decode(errors="replace"), end="", flush=True)
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n[interrupted] Stopping ...")
        channel.close()
    return channel.recv_exit_status()
