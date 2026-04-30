"""
sync_dirs.py — Copy new files from A to B (missing-only, non-destructive).

Rules:
  - File in A, missing in B  → copied
  - File in A, exists in B   → skipped (B is not overwritten)
  - File in B, missing in A  → untouched

Supports both local→local and local→SSH transfers.

Usage (local):
    python sync_dirs.py datasets/outdoor_forward_1_davis_with_gt /mnt/usb/datasets/euroc/outdoor_forward_1_davis_with_gt
    python sync_dirs.py datasets/ /mnt/usb/datasets --dry-run

Usage (SSH):
    python sync_dirs.py datasets/outdoor_forward_1_davis_with_gt /mnt/usb/datasets/euroc/outdoor_forward_1_davis_with_gt --host pi5
    python sync_dirs.py datasets/config /mnt/usb/datasets/config --host pi5 --dry-run

Requirements (SSH only):
    pip install paramiko
"""

import argparse
import os
import shutil


# ---------------------------------------------------------------------------
# Local sync
# ---------------------------------------------------------------------------

def sync_dirs(src: str, dst: str, dry_run: bool = False) -> tuple[int, int]:
    """
    Recursively copy files from src → dst, skipping files already present in dst.
    Both src and dst are local paths.

    Returns:
        (copied, skipped) counts
    """
    copied  = 0
    skipped = 0

    for root, _dirs, files in os.walk(src):
        rel      = os.path.relpath(root, src)
        dst_root = dst if rel == "." else os.path.join(dst, rel)

        for fname in sorted(files):
            src_path = os.path.join(root, fname)
            dst_path = os.path.join(dst_root, fname)

            if os.path.exists(dst_path):
                print(f"  skip   {dst_path}")
                skipped += 1
            else:
                size_kb = os.path.getsize(src_path) / 1024
                if dry_run:
                    print(f"  [dry]  {dst_path}  ({size_kb:.1f} KB)")
                else:
                    os.makedirs(dst_root, exist_ok=True)
                    shutil.copy2(src_path, dst_path)
                    print(f"  copy   {dst_path}  ({size_kb:.1f} KB)")
                copied += 1

    return copied, skipped


# ---------------------------------------------------------------------------
# SSH sync
# ---------------------------------------------------------------------------

def sync_dirs_ssh(src: str, dst: str, host: str,
                  user: str | None = None,
                  password: str | None = None,
                  dry_run: bool = False) -> tuple[int, int]:
    """
    Recursively copy files from local src → remote dst over SFTP,
    skipping files already present on the remote.

    SSH credentials default to the SSH agent / ~/.ssh/config; pass user and
    password explicitly to override (or set the SSH_USER / SSH_PASSWORD
    environment variables before invoking).

    Returns:
        (copied, skipped) counts
    """
    import paramiko

    user     = user     or os.environ.get("SSH_USER",     os.environ.get("USER", "pi"))
    password = password or os.environ.get("SSH_PASSWORD")

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    print(f"Connecting to {user}@{host} ...")
    client.connect(host, username=user, password=password, timeout=10)
    print("Connected.\n")

    sftp    = client.open_sftp()
    copied  = 0
    skipped = 0

    try:
        for root, _dirs, files in os.walk(src):
            rel         = os.path.relpath(root, src)
            remote_root = dst if rel == "." else f"{dst}/{rel.replace(os.sep, '/')}"

            if not dry_run:
                _sftp_makedirs(sftp, remote_root)

            for fname in sorted(files):
                src_path    = os.path.join(root, fname)
                remote_path = f"{remote_root}/{fname}"

                if _sftp_exists(sftp, remote_path):
                    print(f"  skip   {remote_path}")
                    skipped += 1
                else:
                    size_kb = os.path.getsize(src_path) / 1024
                    if dry_run:
                        print(f"  [dry]  {remote_path}  ({size_kb:.1f} KB)")
                    else:
                        print(f"  upload {remote_path}  ({size_kb:.1f} KB)", end="", flush=True)
                        sftp.put(src_path, remote_path)
                        print("  OK")
                    copied += 1
    finally:
        sftp.close()
        client.close()

    return copied, skipped


def _sftp_exists(sftp, path: str) -> bool:
    try:
        sftp.stat(path)
        return True
    except FileNotFoundError:
        return False


def _sftp_makedirs(sftp, path: str) -> None:
    parts   = path.strip("/").split("/")
    current = ""
    for part in parts:
        current = f"/{part}" if not current else f"{current}/{part}"
        try:
            sftp.stat(current)
        except FileNotFoundError:
            sftp.mkdir(current)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Copy new files from A to B — existing files in B are never touched"
    )
    parser.add_argument("src",      help="local source directory (A)")
    parser.add_argument("dst",      help="destination directory (B) — local path or remote path")
    parser.add_argument("--host",   default=None,
                        help="SSH target — hostname or user@host (e.g. pi5 or pi@pi5). "
                             "Omit for local copy.")
    parser.add_argument("--user",   default=None,
                        help="SSH user. Defaults to $SSH_USER, then $USER, then 'pi'. "
                             "Ignored if user@host given in --host.")
    parser.add_argument("--dry-run", action="store_true",
                        help="print what would be copied without doing anything")
    args = parser.parse_args()

    src = os.path.abspath(args.src)
    if not os.path.isdir(src):
        print(f"[error] Source not found: {src}")
        raise SystemExit(1)

    mode = "dry run" if args.dry_run else "copy new files only"
    print(f"src  : {src}")
    print(f"dst  : {args.dst}" + (f"  (via SSH {args.host})" if args.host else ""))

    print(f"mode : {mode}\n")

    if args.host:
        # Accept both "pi5" and "user@pi5"
        if "@" in args.host:
            user, host = args.host.split("@", 1)
        else:
            user, host = args.user, args.host
        copied, skipped = sync_dirs_ssh(
            src, args.dst,
            host=host, user=user,
            dry_run=args.dry_run,
        )
    else:
        copied, skipped = sync_dirs(src, args.dst, dry_run=args.dry_run)

    print(f"\ndone — copied: {copied}  skipped: {skipped}")


if __name__ == "__main__":
    main()
