#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
bin=$(mktemp /tmp/usb-protocol-test.XXXXXX)
trap 'rm -f "$bin"' EXIT
cc -std=c11 -O2 -Wall -Wextra -Werror -fsanitize=undefined \
  -ICore/application test/usb/test_protocol.c Core/application/host_protocol.c -o "$bin"
"$bin"
PYTHONDONTWRITEBYTECODE=1 python3 test/usb/test_response_client.py
