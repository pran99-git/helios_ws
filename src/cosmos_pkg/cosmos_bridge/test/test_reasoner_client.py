"""Tests for the reasoner HTTP client, with the transport stubbed out."""

import base64
from unittest import mock

import pytest
import requests
from cosmos_bridge.decision import Decision
from cosmos_bridge.reasoner_client import ReasonerClient, ReasonerError


def make_client() -> ReasonerClient:
    return ReasonerClient("http://127.0.0.1:8000/", "cosmos3-edge", timeout=1.0)


def reply(content: str | None) -> mock.Mock:
    response = mock.Mock()
    response.raise_for_status.return_value = None
    response.json.return_value = {"choices": [{"message": {"content": content}}]}
    return response


def test_request_carries_the_frame_the_target_and_the_schema() -> None:
    body = make_client().request_body(b"\xff\xd8jpeg", "the door")
    content = body["messages"][0]["content"]
    assert (
        content[0]["image_url"]["url"]
        == "data:image/jpeg;base64," + base64.b64encode(b"\xff\xd8jpeg").decode()
    )
    assert "Target: the door." in content[1]["text"]
    assert body["chat_template_kwargs"] == {"enable_thinking": False}
    assert body["response_format"]["type"] == "json_schema"
    assert body["temperature"] == 0.0


def test_a_valid_answer_becomes_a_decision() -> None:
    client = make_client()
    with mock.patch.object(
        client._session,
        "post",
        return_value=reply('{"command":"goto","point":[10,20]}'),
    ) as post:
        assert client.decide(b"x", "the door") == Decision("goto", (10, 20))
    assert post.call_args.args[0] == "http://127.0.0.1:8000/v1/chat/completions"


def test_a_transport_failure_is_a_reasoner_error() -> None:
    client = make_client()
    with (
        mock.patch.object(
            client._session, "post", side_effect=requests.ConnectionError("refused")
        ),
        pytest.raises(ReasonerError),
    ):
        client.decide(b"x", "the door")


def test_a_schema_violation_is_a_reasoner_error() -> None:
    client = make_client()
    with (
        mock.patch.object(
            client._session,
            "post",
            return_value=reply('{"command":"fly","point":[1,1]}'),
        ),
        pytest.raises(ReasonerError),
    ):
        client.decide(b"x", "the door")


def test_an_empty_answer_is_a_reasoner_error() -> None:
    client = make_client()
    with (
        mock.patch.object(client._session, "post", return_value=reply(None)),
        pytest.raises(ReasonerError),
    ):
        client.decide(b"x", "the door")


def test_exploration_asks_for_a_point_only() -> None:
    client = make_client()
    body = client.explore_body(b"jpeg", "the kitchen")
    assert body["response_format"]["json_schema"]["schema"]["required"] == ["point"]
    assert "searching for the kitchen" in body["messages"][0]["content"][1]["text"]
    with mock.patch.object(
        client._session, "post", return_value=reply('{"point":[600,480]}')
    ):
        assert client.explore_point(b"jpeg", "the kitchen") == (600, 480)


def test_a_goal_photo_is_described_as_a_phrase() -> None:
    client = make_client()
    body = client.describe_body(b"jpeg")
    assert body["response_format"]["json_schema"]["schema"]["required"] == ["target"]
    with mock.patch.object(
        client._session, "post", return_value=reply('{"target":"the red crate."}')
    ):
        assert client.describe(b"jpeg") == "the red crate"


def test_explain_asks_for_thinking_and_free_text() -> None:
    body = ReasonerClient("http://x", "m", 1.0).explain_body(b"jpg", "the shredder")
    assert body["chat_template_kwargs"] == {"enable_thinking": True}
    assert "response_format" not in body
    assert "the shredder" in body["messages"][0]["content"][1]["text"]


def test_scan_asks_for_at_least_one_object() -> None:
    body = ReasonerClient("http://x", "m", 1.0).scan_body(b"jpg", 6)
    visible = body["response_format"]["json_schema"]["schema"]["properties"]["visible"]
    assert visible["minItems"] == 1 and visible["maxItems"] == 6


def test_recall_is_text_only_and_bounded() -> None:
    body = ReasonerClient("http://x", "m", 1.0).recall_body("mug", ["a", "b"], False)
    assert isinstance(body["messages"][0]["content"], str)
    assert "0: a\n1: b" in body["messages"][0]["content"]
    places = body["response_format"]["json_schema"]["schema"]["properties"]["places"]
    assert places["items"]["maximum"] == 1 and places["maxItems"] == 3
    assert body["chat_template_kwargs"] == {"enable_thinking": False}
