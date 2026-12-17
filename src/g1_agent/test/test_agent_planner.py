from __future__ import annotations

import json

import pytest

from g1_agent.runtime import planner
from g1_agent.runtime.planner import (
    LLMError,
    OpenAICompatibleChatModel,
    parse_chat_completion,
)


def test_parse_chat_completion_extracts_content_and_tool_calls():
    turn = parse_chat_completion(
        {
            "choices": [
                {
                    "message": {
                        "content": "checking",
                        "tool_calls": [
                            {
                                "id": "call_1",
                                "type": "function",
                                "function": {
                                    "name": "get_world_state",
                                    "arguments": "{}",
                                },
                            }
                        ],
                    }
                }
            ]
        }
    )
    assert turn.content == "checking"
    assert len(turn.tool_calls) == 1
    assert turn.tool_calls[0].name == "get_world_state"
    assert turn.tool_calls[0].arguments == {}
    assert turn.tool_calls[0].argument_error is None


def test_parse_chat_completion_marks_bad_arguments():
    turn = parse_chat_completion(
        {
            "choices": [
                {
                    "message": {
                        "content": None,
                        "tool_calls": [
                            {
                                "function": {
                                    "name": "move",
                                    "arguments": "{not json",
                                }
                            }
                        ],
                    }
                }
            ]
        }
    )
    assert turn.content == ""
    assert turn.tool_calls[0].argument_error is not None


def test_parse_chat_completion_accepts_list_content_and_rejects_empty_choices():
    turn = parse_chat_completion(
        {
            "choices": [
                {
                    "message": {
                        "content": [{"type": "text", "text": "hello"}, {"text": " world"}]
                    }
                }
            ]
        }
    )
    assert turn.content == "hello world"
    with pytest.raises(LLMError):
        parse_chat_completion({"choices": []})


class _FakeResponse:
    def __init__(self, payload):
        self._payload = json.dumps(payload).encode("utf-8")

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        return False

    def read(self):
        return self._payload


def test_openai_compatible_client_builds_request_and_parses_response(monkeypatch):
    captured = {}
    response = {
        "choices": [
            {"message": {"content": "ok", "tool_calls": []}}
        ]
    }

    def fake_urlopen(request, timeout=None):
        captured["request"] = request
        captured["timeout"] = timeout
        return _FakeResponse(response)

    monkeypatch.setattr(planner.urlrequest, "urlopen", fake_urlopen)
    model = OpenAICompatibleChatModel(
        base_url="http://llm.example/v1",
        model="test-model",
        api_key="test-key",
        timeout_s=7,
    )
    turn = model.complete(
        [{"role": "user", "content": "hello"}],
        [{"type": "function", "function": {"name": "x", "parameters": {}}}],
    )

    assert turn.content == "ok"
    request = captured["request"]
    assert request.full_url == "http://llm.example/v1/chat/completions"
    assert captured["timeout"] == 7.0
    assert request.get_header("Authorization") == "Bearer test-key"
    body = json.loads(request.data.decode("utf-8"))
    assert body["model"] == "test-model"
    assert body["tool_choice"] == "auto"
    assert body["tools"][0]["function"]["name"] == "x"
