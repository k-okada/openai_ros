#!/bin/bash
# Resolves a short model alias to its Hugging Face GGUF repo + filenames and
# execs llama.cpp's `llama-server` for it, exposing an OpenAI-compatible
# endpoint that openai_ros's existing `endpoint` param can point at as-is
# (see README.md's llama-cpp-python example -- this is the same pattern,
# just the newer "llama.cpp itself", not the older llama-cpp-python bindings
# project). `--alias` makes the server report the short alias (not the GGUF
# file path) via /v1/models, matching whatever `model` openai_node.py is
# told to expect.
set -euo pipefail

MODEL_ALIAS="$1"
PORT="$2"
N_GPU_LAYERS="$3"
CTX_SIZE="$4"

# curl's own progress meter updates one line in place via carriage returns,
# which never shows up as a new log line under `ros2 launch`/`roslaunch`'s
# output capture -- from there it looks identical to a hang until the whole
# (multi-GB, multi-minute on a first run) file finishes. Download silently
# in the background instead and print our own newline-terminated progress
# every few seconds, so it's visible there too.
fetch_with_progress() {
  local url="$1" dest="$2"
  local total
  total="$(curl -sIL "$url" 2>/dev/null | tr -d '\r' | awk 'BEGIN{IGNORECASE=1} /^content-length:/{v=$2} END{print v+0}')"
  curl -sS -L -f -o "$dest" "$url" &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    sleep 5
    local size
    size="$(stat -c '%s' "$dest" 2>/dev/null || echo 0)"
    if [ "${total:-0}" -gt 0 ]; then
      echo "serve_local_vlm.sh: $(basename "$dest"): $((size / 1048576))MB / $((total / 1048576))MB ($((size * 100 / total))%)" >&2
    else
      echo "serve_local_vlm.sh: $(basename "$dest"): $((size / 1048576))MB downloaded so far" >&2
    fi
  done
  wait "$pid"
}

# llama-server itself (a prebuilt CUDA release, ~1.1GB incl. cuBLAS) is
# fetched into ROS_HOME (~/.ros by default -- NOT ~/.cache, which is a
# general-purpose dumping ground shared by every other tool on a shared
# workstation; ~/.ros is already ROS-specific/per-user, so this keeps
# openai_ros's own large downloads easy to find and clean up on their own)
# on first launch and reused after, same as the GGUF model files below --
# deliberately NOT vendored into this package's own install tree/.deb: it
# used to be CMake-fetched at build time, but that meant every openai_ros
# .deb would ship an extra ~1.1GB whether or not anyone ever uses
# openai.launch(.xml)'s local_llm option. An even earlier attempt used vllm as a real
# Python/uv dependency instead, which hit repeated --system-site-packages
# conflicts (brotli, scipy, pyOpenSSL) on top of ~9GB of torch/CUDA wheels --
# llama.cpp avoids that whole class of problem either way.
ROS_HOME="${ROS_HOME:-$HOME/.ros}"
LLAMA_CPP_BUILD="b13004"
LLAMA_CPP_DIR="$ROS_HOME/openai_ros/llama_cpp/$LLAMA_CPP_BUILD"
LLAMA_SERVER="$LLAMA_CPP_DIR/llama-server"

if [ ! -x "$LLAMA_SERVER" ]; then
  echo "serve_local_vlm.sh: downloading llama.cpp $LLAMA_CPP_BUILD (first launch only, cached after at $LLAMA_CPP_DIR)..." >&2
  FETCH_DIR="$(mktemp -d)"
  trap 'rm -rf "$FETCH_DIR"' EXIT
  BASE_URL="https://github.com/ggml-org/llama.cpp/releases/download/$LLAMA_CPP_BUILD"
  # "cudart-llama-*" ships the CUDA runtime .so files separately from
  # "llama-*" itself (no static linking), so both get extracted into the
  # same directory; llama-server's own libggml-cuda.so finds them next to
  # itself via $ORIGIN rpath.
  for pkg in "llama-$LLAMA_CPP_BUILD-bin-ubuntu-cuda-12.8-x64.tar.gz" \
             "cudart-llama-$LLAMA_CPP_BUILD-bin-ubuntu-cuda-12.8-x64.tar.gz"; do
    fetch_with_progress "$BASE_URL/$pkg" "$FETCH_DIR/$pkg"
    tar -xzf "$FETCH_DIR/$pkg" -C "$FETCH_DIR"
  done
  mkdir -p "$LLAMA_CPP_DIR"
  cp "$FETCH_DIR/llama-$LLAMA_CPP_BUILD"/* "$LLAMA_CPP_DIR/"
  cp "$FETCH_DIR/cudart-llama-$LLAMA_CPP_BUILD-bin-ubuntu-cuda-12.8-x64"/* "$LLAMA_CPP_DIR/"
fi

# Official Qwen3-VL GGUF repos (Instruct variants): each ships a plain F16
# version plus Q4_K_M/Q8_0 quantizations of the language model, and a
# separate mmproj (vision encoder) file in F16/Q8_0. Q4_K_M + mmproj-F16 is
# llama.cpp's own common recommendation (keep the small vision encoder at
# full precision, quantize the much larger language model).
# Two spellings accepted per size: our own short "qwen3vl-Nb" alias, and
# "qwen3-vl:Nb-instruct" (Ollama's `name:tag` naming for the same model),
# for anyone used to typing it that way.
case "$MODEL_ALIAS" in
  qwen3vl-2b|qwen3-vl:2b-instruct) REPO="Qwen/Qwen3-VL-2B-Instruct-GGUF"; LM_FILE="Qwen3VL-2B-Instruct-Q4_K_M.gguf"; MMPROJ_FILE="mmproj-Qwen3VL-2B-Instruct-F16.gguf" ;;
  qwen3vl-4b|qwen3-vl:4b-instruct) REPO="Qwen/Qwen3-VL-4B-Instruct-GGUF"; LM_FILE="Qwen3VL-4B-Instruct-Q4_K_M.gguf"; MMPROJ_FILE="mmproj-Qwen3VL-4B-Instruct-F16.gguf" ;;
  qwen3vl-8b|qwen3-vl:8b-instruct) REPO="Qwen/Qwen3-VL-8B-Instruct-GGUF"; LM_FILE="Qwen3VL-8B-Instruct-Q4_K_M.gguf"; MMPROJ_FILE="mmproj-Qwen3VL-8B-Instruct-F16.gguf" ;;
  *)
    echo "serve_local_vlm.sh: unknown model alias '$MODEL_ALIAS' -- expected qwen3vl-2b/4b/8b (or qwen3-vl:2b/4b/8b-instruct)" >&2
    exit 1
    ;;
esac

# Download-once-reuse-after cache, keyed by repo+filename (mirrors what
# huggingface_hub's own cache gives transformers/vllm callers for free --
# llama-server has no such built-in cache, so this is the equivalent for it).
CACHE_DIR="$ROS_HOME/openai_ros/gguf/$REPO"
mkdir -p "$CACHE_DIR"

download_if_missing() {
  local filename="$1"
  local dest="$CACHE_DIR/$filename"
  if [ -f "$dest" ]; then
    return
  fi
  echo "serve_local_vlm.sh: downloading $REPO/$filename (first launch only, cached after at $dest)..." >&2
  fetch_with_progress "https://huggingface.co/$REPO/resolve/main/$filename" "$dest.part"
  mv "$dest.part" "$dest"
}

download_if_missing "$LM_FILE"
download_if_missing "$MMPROJ_FILE"

exec "$LLAMA_SERVER" \
  --model "$CACHE_DIR/$LM_FILE" \
  --mmproj "$CACHE_DIR/$MMPROJ_FILE" \
  --alias "$MODEL_ALIAS" \
  --port "$PORT" \
  --host 127.0.0.1 \
  --n-gpu-layers "$N_GPU_LAYERS" \
  --ctx-size "$CTX_SIZE"
