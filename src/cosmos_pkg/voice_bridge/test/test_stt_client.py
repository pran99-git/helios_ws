from unittest import mock

import pytest
import requests
from voice_bridge.stt_client import SttError, transcribe


def reply(body: object) -> mock.Mock:
    response = mock.Mock()
    response.json.return_value = body
    return response


def test_the_transcript_is_returned() -> None:
    with mock.patch("requests.post", return_value=reply({"text": "Stop."})) as post:
        assert transcribe("http://h:1/", b"\0\0", 2.0) == "Stop."
    assert post.call_args.args[0] == "http://h:1/transcribe"


@pytest.mark.parametrize("failure", [requests.ConnectionError("down"), None])
def test_failures_raise_stt_error(failure: Exception | None) -> None:
    patch = (
        mock.patch("requests.post", side_effect=failure)
        if failure
        else mock.patch("requests.post", return_value=reply({"words": []}))
    )
    with patch, pytest.raises(SttError):
        transcribe("http://h:1", b"\0\0", 2.0)
