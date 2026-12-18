import base64
import io
import json
import os
import time
from typing import Optional
from urllib.parse import urlparse

from openai import AzureOpenAI, OpenAI

client = None
max_tokens = None
model = None
logger = None
endpoint = None  # 'chat' or 'legacy', set by setup()
available_models = []


def setup(log, backend: Optional[str] = None, endpoint_url: Optional[str] = None, key: Optional[str] = None,
          azure_api_version: str = '2024-07-01-preview', max_tokens_: int = 256, model_: str = 'gpt-4o-mini'):
    global client, max_tokens, model, logger, endpoint, available_models
    logger = log
    max_tokens = max_tokens_
    model = model_

    if backend and backend != 'auto':
        logger.debug("Backend is set to " + backend)
    elif (urlparse(endpoint_url or '').hostname or '').endswith('.azure.com'):
        backend = "azure"
    else:
        backend = "openai"

    logger.info("Using " + backend + " backend")

    # openai and azure both read OPENAI_API_KEY when key is empty, the same as the realtime node
    # (and as the launch files did with $(optenv OPENAI_API_KEY)); llama never sends it to a local server
    if backend != "llama" and not key:
        key = os.environ.get("OPENAI_API_KEY") or None

    # Confirmed real incident (2026-12): the ROS2 venv's include-system-
    # site-packages=true pulls in this machine's old system 'python3-brotli'
    # (Debian package), which the openai SDK's bundled httpx2 then picks up
    # and advertises via Accept-Encoding -- and that old build lacks the
    # 'output_buffer_limit' kwarg httpx2 passes to Decompressor.process(),
    # crashing the node the first time the server actually answers with a
    # brotli-encoded response. Overriding Accept-Encoding here (httpx2
    # merges user headers over its own auto-negotiated default) means the
    # server never picks brotli in the first place, so there's nothing to
    # decode and no need to pin a compatible Brotli package at all.
    no_brotli_headers = {"Accept-Encoding": "gzip, deflate"}
    if backend == "llama":
        if not endpoint_url:
            logger.error("The llama backend requires an endpoint")
            return False
        client = OpenAI(api_key=key or 'not-needed-for-local-llama-cpp', base_url=endpoint_url,
                        default_headers=no_brotli_headers)
    elif backend == "openai":
        if endpoint_url is None or len(endpoint_url) == 0:
            client = OpenAI(api_key=key, default_headers=no_brotli_headers)
        else:
            client = OpenAI(api_key=key, base_url=endpoint_url, default_headers=no_brotli_headers)
    elif backend == "azure":
        if not endpoint_url:
            logger.error("The azure backend requires an endpoint, e.g. https://<resource>.openai.azure.com")
            return False
        client = AzureOpenAI(api_key=key, azure_endpoint=endpoint_url, api_version=azure_api_version,
                             default_headers=no_brotli_headers)
    else:
        logger.error("Invalid backend: " + backend)
        return False

    available_models = [m.id for m in client.models.list()]

    if model not in available_models:
        logger.error(model + " is not an available model")
        logger.error(str(available_models))
        return False

    endpoint = "chat"
    try:
        client.chat.completions.create(model=model, messages=[{"role": "user", "content": "ignore this message"}], max_tokens=1)
    except:
        endpoint = "legacy"

    logger.info("Using " + model + " though " + endpoint + " endpoint")
    return True


def legacy_servicer(req):
    global client, max_tokens, model

    start = time.monotonic()
    try:
        response = client.completions.create(model=model, prompt=req.prompt, temperature=req.temperature, max_tokens=max_tokens)
        logger.info("legacy_servicer: {:.2f}s".format(time.monotonic() - start))

        completion_tokens = response.usage.completion_tokens
        # When response is not working, completion_tokens is None, which chase error on CompleteResponse format(int32)
        if not isinstance(completion_tokens, int):
            completion_tokens = -1
        return dict(
            finish_reason=response.choices[0].finish_reason,
            text=response.choices[0].text,
            model=response.model,
            completion_tokens=completion_tokens,
            prompt_tokens=response.usage.prompt_tokens,
            total_tokens=response.usage.total_tokens,
        )
    except Exception as e:
        logger.error("legacy_servicer failed after {:.2f}s: {}".format(time.monotonic() - start, e))
        return dict(finish_reason="error", text="", model="",
                    completion_tokens=-1, prompt_tokens=-1, total_tokens=-1)

def chat_servicer(req):
    global client, max_tokens, model

    start = time.monotonic()
    try:
        response = client.chat.completions.create(model=model, messages=[{"role": "user", "content": req.prompt}], temperature=req.temperature, max_tokens=max_tokens)
        logger.info("chat_servicer: {:.2f}s".format(time.monotonic() - start))

        completion_tokens = response.usage.completion_tokens
        # When response is not working, completion_tokens is None, which chase error on CompleteResponse format(int32)
        if not isinstance(completion_tokens, int):
            completion_tokens = -1
        return dict(
            finish_reason=response.choices[0].finish_reason,
            text=response.choices[0].message.content,
            model=response.model,
            completion_tokens=completion_tokens,
            prompt_tokens=response.usage.prompt_tokens,
            total_tokens=response.usage.total_tokens,
        )
    except Exception as e:
        logger.error("chat_servicer failed after {:.2f}s: {}".format(time.monotonic() - start, e))
        return dict(finish_reason="error", text="", model="",
                    completion_tokens=-1, prompt_tokens=-1, total_tokens=-1)

def chat_completions_servicer(req):
    # Confirmed real incident: an uncaught exception here (e.g. a
    # transient OpenAI API error) leaves this service call's future
    # pending forever on the CALLER's side, hanging the caller's VQA
    # loop indefinitely on the very next trigger -- the process stays
    # alive (near-0% CPU) but never answers again. Always return a
    # response, matching audio_speech_servicer's own try/except
    # right below.
    global client

    start = time.monotonic()
    try:
        kwargs = dict(model=req.model, messages=json.loads(req.messages), temperature=req.temperature, frequency_penalty=req.frequency_penalty)
        if req.max_tokens > 0:
            kwargs['max_tokens'] = req.max_tokens
        response = client.chat.completions.create(**kwargs)
        logger.info("chat_completions_servicer: {:.2f}s".format(time.monotonic() - start))

        completion_tokens = response.usage.completion_tokens
        # When response is not working, completion_tokens is None, which chase error on CompleteResponse format(int32)
        if not isinstance(completion_tokens, int):
            completion_tokens = -1
        return dict(
            finish_reason=response.choices[0].finish_reason,
            content=response.choices[0].message.content,
            model=response.model,
            completion_tokens=completion_tokens,
            prompt_tokens=response.usage.prompt_tokens,
            total_tokens=response.usage.total_tokens,
        )
    except Exception as e:
        logger.error("chat_completions_servicer failed after {:.2f}s: {}".format(time.monotonic() - start, e))
        return dict(finish_reason="error", content="", model="",
                    completion_tokens=-1, prompt_tokens=-1, total_tokens=-1)

def audio_speech_servicer(req):
    global client

    start = time.monotonic()
    try:
        kwargs = dict(model=req.model, input=req.input, voice=req.voice)
        if len(req.response_format) > 0:
            kwargs['response_format'] = req.response_format
        response = client.audio.speech.create(**kwargs)
        logger.info("audio_speech_servicer: {:.2f}s".format(time.monotonic() - start))
        return dict(content=base64.b64encode(response.content))
    except Exception as e:
        logger.error("audio_speech_servicer failed after {:.2f}s: {}".format(time.monotonic() - start, e))
        return dict(content=b"")

def embedding_servicer(req):
    global client
    start = time.monotonic()
    try:
        response = client.embeddings.create(
            input=[req.input],
            model=req.model,
        )
        logger.info("embedding_servicer: {:.2f}s".format(time.monotonic() - start))
        return dict(
            embedding=response.data[0].embedding,
            model=response.model,
            prompt_tokens=response.usage.prompt_tokens,
            total_tokens=response.usage.total_tokens,
        )
    except Exception as e:
        logger.error("embedding_servicer failed after {:.2f}s: {}".format(time.monotonic() - start, e))
        return dict(embedding=[], model="", prompt_tokens=-1, total_tokens=-1)

def generate_image_servicer(req):
    global client

    start = time.monotonic()
    try:
        kwargs = dict(model=req.model, prompt=req.prompt)
        if req.size:
            kwargs['size'] = req.size
        if req.quality:
            kwargs['quality'] = req.quality
        if req.background:
            kwargs['background'] = req.background
        if len(req.reference_image) > 0:
            reference = io.BytesIO(bytes(req.reference_image))
            reference.name = 'reference.' + (req.reference_image_format or 'png')
            response = client.images.edit(image=[reference], **kwargs)
        else:
            response = client.images.generate(**kwargs)
        logger.info("generate_image_servicer: {:.2f}s".format(time.monotonic() - start))
        return dict(content=base64.b64decode(response.data[0].b64_json))
    except Exception as e:
        logger.error("generate_image_servicer failed after {:.2f}s: {}".format(time.monotonic() - start, e))
        return dict(content=b"")
