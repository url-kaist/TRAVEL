#!/usr/bin/env python3
"""Fetch a labelled subset of RELLIS-3D (Ouster OS1-64 scans + point labels).

RELLIS-3D (Jiang et al., ICRA 2021, CC BY-NC-SA 3.0) is freely downloadable
from Hugging Face without registration. The full Ouster archive is 14 GB, so
this script reads only the members it needs with HTTP range requests
(``remotezip``) and writes a SemanticKITTI-style layout:

    <out>/<seq>/velodyne/<frame>.bin   (N x 4 float32, XYZI)
    <out>/<seq>/labels/<frame>.label   (N uint32, semantic id in low 16 bits)

Usage:
    fetch_rellis.py <out_dir> [--stride 50] [--seqs 00000,00001,...]
    fetch_rellis.py <out_dir> --example     # 8-frame 24 MB example archive
"""

import argparse
import io
import os
import urllib.request
import zipfile

BASE = "https://huggingface.co/buckets/maskjp/RELLIS3D/resolve/"
BIN_ZIP = BASE + "Rellis_3D_os1_cloud_node_kitti_bin.zip"
LABEL_ZIP = BASE + "Rellis_3D_os1_cloud_node_semantickitti_label_id_20210614.zip"
EXAMPLE_ZIP = BASE + "Rellis_3D_lidar_example.zip"


def _write(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(data)


def fetch_example(out_dir):
    with urllib.request.urlopen(EXAMPLE_ZIP, timeout=120) as resp:  # nosec B310
        blob = resp.read()
    with zipfile.ZipFile(io.BytesIO(blob)) as z:
        for name in z.namelist():
            stem = os.path.basename(name)
            if name.endswith(".bin"):
                _write(os.path.join(out_dir, "example", "velodyne", stem), z.read(name))
            elif name.endswith(".label"):
                _write(os.path.join(out_dir, "example", "labels", stem), z.read(name))


def fetch_subset(out_dir, stride, seqs):
    from remotezip import RemoteZip

    with RemoteZip(BIN_ZIP) as zb, RemoteZip(LABEL_ZIP) as zl:
        labels = {}
        for name in zl.namelist():
            if name.endswith(".label"):
                parts = name.split("/")
                labels[(parts[1], parts[-1][:-6])] = name
        bins = {}
        for name in zb.namelist():
            if name.endswith(".bin"):
                parts = name.split("/")
                bins[(parts[1], parts[-1][:-4])] = name
        keys = sorted(k for k in bins if k in labels and k[0] in seqs and int(k[1]) % stride == 0)
        print(f"fetching {len(keys)} scans (stride {stride}, sequences {','.join(seqs)})", flush=True)
        for i, (seq, frame) in enumerate(keys):
            vpath = os.path.join(out_dir, seq, "velodyne", frame + ".bin")
            lpath = os.path.join(out_dir, seq, "labels", frame + ".label")
            if not os.path.exists(vpath):
                _write(vpath, zb.read(bins[(seq, frame)]))
            if not os.path.exists(lpath):
                _write(lpath, zl.read(labels[(seq, frame)]))
            if (i + 1) % 25 == 0:
                print(f"  {i + 1}/{len(keys)}", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out_dir")
    ap.add_argument("--stride", type=int, default=50)
    ap.add_argument("--seqs", default="00000,00001,00002,00003,00004")
    ap.add_argument("--example", action="store_true")
    args = ap.parse_args()
    if args.example:
        fetch_example(args.out_dir)
    else:
        fetch_subset(args.out_dir, args.stride, args.seqs.split(","))
    print("done:", args.out_dir)


if __name__ == "__main__":
    main()
