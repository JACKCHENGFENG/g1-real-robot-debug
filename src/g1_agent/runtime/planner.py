"""Model adapters and the small message protocol used by the agent loop.

The default adapter targets an OpenAI-compatible ``/chat/completions`` API
with function calling, using only the Python standard library. Any endpoint
that speaks that protocol can be used; the base URL, model and API key come
from environment variables configured in ``config/agent.yaml``.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any, Protocol
from urllib import error as urlerror
from urllib import request as urlrequest


class LLMError(RuntimeError):
    """The model backend failed or returned an unusable response."""


@dataclass
class ToolCall:
    id: str
    name: str
    arguments: dict[str, Any] = field(default_factory=dict)
    argument_error: str | None = None


@dataclass
class AssistantTurn:
    content: str = ""
    tool_calls: list[ToolCall] = field(default_factory=list)


class ChatModel(Protocol):
    model_id: str

    def complete(
        self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]
    ) -> AssistantTurn:
        """Return one assistant turn for the supplied transcript."""


def _text_content(content: Any) -> str:
    if content is None:
        return ""
    if isinstance(content, str):
        return content
    if isinstance(content, list):
        parts = []
        for item in content:
            if isinstance(item, str):
                parts.append(item)
            elif isinstance(item, dict) and isinstance(item.get("text"), str):
                parts.append(item["text"])
        return "".join(parts)
    return str(content)


def parse_chat_completion(data: dict[str, Any]) -> AssistantTurn:
    choices = data.get("choices")
    if not isinstance(choices, list) or not choices:
        detail = data.get("error")
        raise LLMError(f"model response has no choices: {detail or data}")
    choice = choices[0]
    if not isinstance(choice, dict):
        raise LLMError("model response choice is not an object")
    message = choice.get("message")
    if not isinstance(message, dict):
        raise LLMError("model response has no message")

    tool_calls: list[ToolCall] = []
    raw_calls = message.get("tool_calls") or []
    if not isinstance(raw_calls, list):
        raise LLMError("model response tool_calls is not a list")
    for index, raw in enumerate(raw_calls):
        if not isinstance(raw, dict):
            continue
        function = raw.get("function")
        if not isinstance(function, dict):
            continue
        name = function.get("name")
        if not isinstance(name, str) or not name:
            continue
        arguments: dict[str, Any] = {}
        argument_error: str | None = None
        raw_arguments = function.get("arguments", "{}")
        if isinstance(raw_arguments, dict):
            arguments = raw_arguments
        else:
            try:
                parsed = json.loads(raw_arguments or "{}")
            except (TypeError, json.JSONDecodeError) as exc:
                argument_error = f"arguments are not valid JSON: {exc}"
            else:
                if isinstance(parsed, dict):
                    arguments = parsed
                else:
                    argument_error = "arguments must be a JSON object"
        tool_calls.append(
            ToolCall(
                id=str(raw.get("id") or f"call_{index}"),
                name=name,
                arguments=arguments,
                argument_error=argument_error,
            )
        )

    return AssistantTurn(
        content=_text_content(message.get("content")),
        tool_calls=tool_calls,
    )


class OpenAICompatibleChatModel:
    """Minimal function-calling client for OpenAI-compatible chat APIs."""

    def __init__(
        self,
        *,
        base_url: str,
        model: str,
        api_key: str | None = None,
        timeout_s: float = 120.0,
        temperature: float = 0.0,
    ) -> None:
        if not base_url.strip():
            raise ValueError("base_url must not be empty")
        if not model.strip():
            raise ValueError("model must not be empty")
        base = base_url.rstrip("/")
        self.endpoint = (
            base
            if base.endswith("/chat/completions")
            else base + "/chat/completions"
        )
        self.model = model.strip()
        self.model_id = f"openai-compatible:{self.model}"
        self.api_key = api_key.strip() if api_key else None
        self.timeout_s = float(timeout_s)
        self.temperature = float(temperature)

    def complete(
        self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]
    ) -> AssistantTurn:
        payload: dict[str, Any] = {
            "model": self.model,
            "messages": messages,
            "temperature": self.temperature,
        }
        if tools:
            payload["tools"] = tools
            payload["tool_choice"] = "auto"

        headers = {"Content-Type": "application/json", "Accept": "application/json"}
        if self.api_key:
            headers["Authorization"] = f"Bearer {self.api_key}"
        request = urlrequest.Request(
            self.endpoint,
            data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
            headers=headers,
            method="POST",
        )
        try:
            with urlrequest.urlopen(request, timeout=self.timeout_s) as response:
                raw = response.read().decode("utf-8", errors="replace")
        except urlerror.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")[:2000]
            raise LLMError(f"model HTTP {exc.code} from {self.endpoint}: {body}") from exc
        except (urlerror.URLError, TimeoutError, OSError) as exc:
            raise LLMError(f"model request failed: {exc}") from exc

        try:
            data = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise LLMError(f"model returned non-JSON: {raw[:500]}") from exc
        if not isinstance(data, dict):
            raise LLMError("model returned a JSON value that is not an object")
        return parse_chat_completion(data)
