"""Strip UTF-8 BOM and any non-ASCII bytes from a config.yaml in place.
OpenCV 4.2 cv::FileStorage YAML parser cannot handle either."""
import sys, pathlib

for p in map(pathlib.Path, sys.argv[1:]):
    raw = p.read_bytes()
    if raw[:3] == b'\xef\xbb\xbf':
        raw = raw[3:]
    cleaned = bytearray()
    for b in raw:
        cleaned.append(b if b < 128 else ord('?'))
    cleaned = bytes(cleaned)
    if cleaned != p.read_bytes():
        p.write_bytes(cleaned)
        print(f"cleaned: {p}")
    else:
        print(f"clean already: {p}")
