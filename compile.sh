#!/bin/bash
set -euo pipefail

mite_source_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cmake -S "$mite_source_dir" -B "$mite_source_dir/build" -DCMAKE_BUILD_TYPE=Release "$@"
cmake --build "$mite_source_dir/build" -j"$(nproc)"
