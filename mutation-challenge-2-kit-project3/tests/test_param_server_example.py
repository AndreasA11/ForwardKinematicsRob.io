"""Example test: a parameter set on /param_server comes back unchanged.

Copy this file to tests/test_<your name>.py to start a new test, then change
the request and the checks. Run it with `make test` while `make run` is
running in another terminal. See the kit's README.md for the rules.
"""

from rosbridge_client import Rosbridge

value = {"speed": 0.5, "joints": ["shoulder", "elbow"]}

with Rosbridge() as ros:  # connects to your runtime on 127.0.0.1:9095
    stored = ros.call_service("/param_server/set_param", {"name": "my_example", "value": value})
    fetched = ros.call_service("/param_server/get_param", {"name": "my_example"})

# The test passes if it ends normally. A failed assert fails it and shows
# its message, so include what you received.
assert stored["result"] is True, stored
assert fetched["result"] is True, fetched
assert fetched["values"]["value"] == value, fetched
assert fetched["values"]["version"] == stored["values"]["version"], (stored, fetched)
