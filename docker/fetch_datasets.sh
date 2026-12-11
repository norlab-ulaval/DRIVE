#!/bin/bash
# Download the six DRIVE paper dataframes (~38 MB) linked from
# https://github.com/norlab-ulaval/Norlab_wiki/wiki/DRIVE-datasets (links expire in 2215).
set -e
OUT=${1:-./paper_datasets}
mkdir -p "$OUT"
B=https://norlab.s3.valeria.science/drive_dataset
get() { curl -fsSL --retry 3 -o "$OUT/$1_dataframe.pkl" "$B/$1_dataframe.pkl/$1_dataframe.pkl?AWSAccessKeyId=5V3YMT506FUVIZE75QOB&Expires=$2&Signature=$3"; }
get husky_snow     7743997664 'sSrcg%2FwMHD%2BPFBkajAvy3fnNIDw%3D'
get husky_tile     7743997687 'dkHyeZX1PlY2B4CKtAUlT4v6V58%3D'
get hd2_snow       7743997526 '16pVuWR81mWshy2ljxusLog8GT8%3D'
get hd2_tile       7743997406 'dSIn4i1aH7YHkxxeDw7UxjzcC0E%3D'
get warthog_gravel 7743997725 'v%2Bf8dp1aNDTXuYmA0%2FwbqfVbrSo%3D'
get warthog_ice    7743997749 'F5JyCbsOBZC1UyYvqQJDwHlwwO0%3D'
ls -la "$OUT"
