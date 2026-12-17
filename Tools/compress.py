#!/usr/bin/env python3

import argparse
import json
import lzma

parser = argparse.ArgumentParser(description="""Compress a JSON file with xz""")
parser.add_argument('filename', metavar='file', help="Input JSON file (output: file.xz)")

args = parser.parse_args()
filename = args.filename

def save_compressed(filename):
    # the .xz file is stored in flash: minify the JSON and compress as much as possible
    with open(filename, 'r') as content_file:
        data = json.load(content_file)
    with lzma.open(filename + '.xz', 'wt', preset=9 | lzma.PRESET_EXTREME) as f:
        json.dump(data, f, separators=(',', ':'))

save_compressed(filename)
