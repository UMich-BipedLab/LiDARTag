#!/bin/bash
# Download the public Google Cartographer Deutsches Museum 3D bag used by the
# false-positive test (253 MB, two VLP-16 lasers, 30.5 s).
# Usage: docker/fetch_cartographer.sh <data_dir>
set -euo pipefail
dir=${1:?usage: $0 <data_dir>}
mkdir -p "$dir"
curl -fL -C - -o "$dir/b3-2016-04-05-15-51-36.bag" \
  https://storage.googleapis.com/cartographer-public-data/bags/backpack_3d/with_intensities/b3-2016-04-05-15-51-36.bag
