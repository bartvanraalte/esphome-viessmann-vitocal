#!/bin/sh
# Tests for the Vitotronic, KM-BUS and Modbus sniffer components.
#   tests/run.sh            host unit tests + config validation of every test YAML
#                                   (validate-reject-*.yaml must fail with their "# expect:" text)
#   tests/run.sh --compile  also compile each test.*.yaml for the ESP32 (slow)
# Test files are named <name>.esp32-idf.yaml (ESP-IDF) or <name>.esp32-ard.yaml (Arduino).
set -eu
cd "$(dirname "$0")"
# Python that has ESPHome installed; override with PYTHON=/path/to/python3.
PY="${PYTHON:-python3}"
WORK="${TMPDIR:-/tmp}/esphome-viessmann-vitocal-tests"
mkdir -p "$WORK"

echo "== Host unit tests"
for t in vitotronic/codec_test kmbus/codec_test modbus_sniffer/splitter_test; do
  bin="$WORK/$(echo "$t" | tr '/' '-')"
  c++ -std=c++17 -Wall -Wextra -Werror -o "$bin" $t.cpp
  "$bin"
done

# Wrap a component test the way ESPHome CI does: a minimal ESP32 node plus the test file.
node() {
  test_file=$1
  name=$(basename "$(dirname "$test_file")")-$(basename "$test_file" .yaml | tr '.' '-')
  dir="$WORK/$name"
  case "$test_file" in *.esp32-ard.yaml) framework=arduino ;; *) framework=esp-idf ;; esac
  rm -rf "$dir" && mkdir -p "$dir"
  cp "$(dirname "$test_file")"/*.yaml "$dir/"
  cat > "$dir/node.yaml" <<YAML
esphome:
  name: test-$(echo "$name" | tr '_' '-' | cut -c1-24)
esp32:
  board: esp32dev
  framework:
    type: $framework
logger:
external_components:
  - source:
      type: local
      path: $(cd .. && pwd)/components
    components: [vitotronic, kmbus, modbus_sniffer]
packages:
  test: !include $(basename "$test_file")
YAML
  echo "$dir/node.yaml"
}

status=0
echo "== Config validation"
for f in components/*/test*.yaml; do
  if "$PY" -m esphome config "$(node "$f")" > "$WORK/out.log" 2>&1; then
    echo "  ok    $f"
  else
    echo "  FAIL  $f"; grep -E "ERROR|Invalid|\[" "$WORK/out.log" | head -5; status=1
  fi
done
# validate-reject-*.yaml must fail validation with the text on their "# expect:" line.
for f in components/*/validate-*.yaml; do
  expect=$(sed -n 's/^# expect: //p' "$f")
  if "$PY" -m esphome config "$(node "$f")" > "$WORK/out.log" 2>&1; then got=pass; else got=fail; fi
  case "$f" in
    */validate-reject-*)
      if [ "$got" = fail ] && [ -n "$expect" ] && grep -qF "$expect" "$WORK/out.log"; then
        echo "  ok    $f (rejected: $expect)"
      else
        echo "  FAIL  $f (expected rejection with \"$expect\")"; grep -E "ERROR|Invalid|\[" "$WORK/out.log" | head -5; status=1
      fi ;;
    *)
      if [ "$got" = pass ]; then echo "  ok    $f (valid)"; else
        echo "  FAIL  $f (expected valid)"; grep -E "ERROR|Invalid|\[" "$WORK/out.log" | head -5; status=1
      fi ;;
  esac
done

if [ "${1:-}" = "--compile" ]; then
  echo "== Compile"
  for f in components/*/test*.yaml; do
    if "$PY" -m esphome compile "$(node "$f")" > "$WORK/out.log" 2>&1; then
      echo "  ok    $f"
    else
      echo "  FAIL  $f"; tr '\r' '\n' < "$WORK/out.log" | grep -E "error" | head -5; status=1
    fi
  done
fi
exit $status
