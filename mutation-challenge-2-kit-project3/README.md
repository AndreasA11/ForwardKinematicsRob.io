# Mutation Challenge 2 kit: Project 3 (Forward Kinematics)

This kit has the two folders every Mutation Challenge 2 submission needs:

| Folder | What it is |
|---|---|
| `tests/` | The course test harness for your own tests (`make test`), with an example test. Same as the first challenge. |
| `visualizer/` | A bare starting point for your own visualizer (`make visualizer`). Required for everyone. |

## Install it

1. Unzip the kit and put **both folders at the top of your project, next to your `Makefile`**,
   so you have `tests/run_tests.py` and `visualizer/server.py`. The folders must be named
   exactly `tests` and `visualizer`.
   - If your project already has a `tests/` folder, keep your own `test_*` files and take
     `run_tests.py` and `rosbridge_client.py` from this kit.
2. Add these two targets to your own `Makefile`. Each command line starts with a **tab**:

   ```make
   .PHONY: test visualizer
   test:
   	@python3 tests/run_tests.py $(TESTS)
   visualizer:
   	python3 visualizer/server.py
   ```

   Keep both out of `build` and `run`: `make build` and `make run` must not compile, start or
   depend on anything in `tests/` or `visualizer/`.
3. Delete or rename the example test (`tests/test_param_server_example.py`) once you have your own; it fails until
   your runtime implements what it checks.
4. Submit to the Mutation Challenge 2 portal. Every case must pass, including
   "Your tests (make test)" and "Visualizer (make visualizer)".

## Run them

Both need your runtime running:

```bash
make run          # terminal 1: your runtime; leave it running
make test         # terminal 2: run every test
make visualizer   # terminal 2 or 3: prints the address to open
```

**Test both in the course container before the challenge.** At the challenge the laptops are
offline and nothing extra is installed. The portal does not run your visualizer: if it does not
start at the challenge, you go without it.

# Your tests

You may submit up to **25 pass/fail tests of your own** with your project. They are not graded.
They are a debugging tool: in the mutation challenge they come with your project into your
container, so you can run them there while you hunt for the bug. Comments in them are removed
there, as in the rest of your code.

| File in `tests/` | What it is |
|---|---|
| `run_tests.py` | Runs your tests. `make test` calls it. Course-supplied. |
| `rosbridge_client.py` | A small Python client for the course TCP/JSON protocol, for your Python tests. Course-supplied; you may change it. |
| `test_param_server_example.py` | An example test. Copy it to start your own. |

### Running your tests

Your runtime has to be running for any test that talks to it:

```bash
make run                                # terminal 1: leave it running
make test                               # terminal 2: run every test
make test TESTS=test_heap_sort.py       # run only the named tests (file or file.py::function)
python3 tests/run_tests.py -v           # also show the output of tests that pass
```

The output looks like this, followed by each failing test's own output:

```text
PASS  test_heap_sort.py  (0.2 s)
FAIL  test_plan_detour.py  (exit status 1)
1 of 2 tests passed
```

`make test` exits with status 0 only when every test passed. In the mutation challenge,
stop `make run` before you run `autograde`: both use port 9095.

### Rules

Follow these so your submission is accepted with your tests in it.

1. **Folder.** Tests live in `tests/` at the top of your project, next to your `Makefile`.
   `make_submission.sh` includes it; if you build `submission.tar.gz` yourself, include it
   too. Keep `run_tests.py` there and keep the `test` target in your `Makefile`:

   ```make
   test:
   	@python3 tests/run_tests.py $(TESTS)
   ```

2. **One file per test**, named `tests/test_<name>.<ext>`; the name is what `make test`
   reports, so make it say what the test checks (`test_pid_controller_works.py`). A Python file
   may instead define functions named `test_<name>`: then each function is one test, reported
   as `test_file.py::test_name`. Other files in `tests/` (helpers, data) must not start with
   `test_`.
3. **At most 25 tests**, counting each test function. `run_tests.py` refuses to run more;
   `python3 tests/run_tests.py --list` shows how it counts yours.
4. **Languages.** Use only what the course environment has. There is no network and nothing can
   be installed.

   | Extension | How it runs | You may use |
   |---|---|---|
   | `.py` | `python3 tests/test_x.py` | the Python 3 standard library |
   | `.sh` | `bash tests/test_x.sh` | bash and standard Unix tools |
   | `.c` | compiled with `cc -std=c17`, then run | C17, POSIX, pthreads, cJSON |
   | `.cpp`, `.cc` | compiled with `c++ -std=c++20`, then run | C++20, POSIX, threads, nlohmann JSON |
   | `.rs` | compiled with `rustc` as one file, then run | the Rust standard library only (no crates) |

   Your tests do not have to be in the language of your project: a C++ project may have Python
   tests.
5. **Pass or fail.** A test passes when it exits with status 0. Anything else fails it,
   including a compile error or running longer than 30 seconds. Tests run one at a time from
   your project root, in name order. Anything a test leaves running is stopped when it ends.
6. **Keep tests out of your build.** `make build` and `make run` must not compile or depend on
   anything in `tests/`. In particular, do not let a wildcard such as `$(wildcard */*.c)` pick up
   test files.
7. **Plain, complete source files.** Save tests as UTF-8 text. Each `.py`, `.c`, `.cpp`, `.cc`,
   `.h`, `.hpp` and `.rs` file in `tests/` must be complete: Python must parse, and comments and
   string literals in C, C++ and Rust must be closed. If one cannot be processed, your project
   cannot be used in the mutation challenge until you fix that file and submit again.
8. **Small.** No binaries, no build output, no large data. `run_tests.py` builds compiled tests
   into `tests/.build/`, which `make_submission.sh` leaves out; leave it out too if you build
   your archive yourself.
9. **Rust projects:** do not add `[dev-dependencies]` to your `Cargo.toml` for your tests. The
   course environment builds offline from a fixed set of crates, and a crate outside that set
   would stop your project from building.

### Writing a test

**Python**, with the supplied client (see `test_*_example.py`):

```python
from rosbridge_client import Rosbridge

with Rosbridge() as ros:
    reply = ros.call_service("/heap_sort", {"numbers": [3, -1, 2.5]})

assert reply["result"] is True, reply
assert reply["values"]["sorted"] == [-1, 2.5, 3], reply
```

A failed `assert` (or any other error) fails the test, and its message is shown, so put what
you received in the message. Several tests can share one file as functions; each runs on its
own, after the file's top-level code:

```python
from rosbridge_client import Rosbridge

def test_heap_sort_sorts_negatives():
    with Rosbridge() as ros:
        reply = ros.call_service("/heap_sort", {"numbers": [2, -5, 0]})
    assert reply["values"]["sorted"] == [-5, 0, 2], reply

def test_heap_sort_accepts_empty_list():
    with Rosbridge() as ros:
        reply = ros.call_service("/heap_sort", {"numbers": []})
    assert reply["result"] is True and reply["values"]["sorted"] == [], reply
```

Comments in your tests are removed in the mutation challenge, like the rest of your code, so
let test names and assert messages say what a test checks. The client also publishes and subscribes:

```python
ros.advertise("/map", "nav_msgs/OccupancyGrid")
ros.publish("/map", grid)
ros.subscribe("/path", "nav_msgs/Path")               # waits until it is registered
plan = ros.next_message("/path", timeout=5)          # the next message on /path
```

Every wait has a timeout and raises `TimeoutError` instead of hanging. Messages are plain
dicts, exactly as in the course's rosbridge protocol document.

**C, C++ or Rust:** connect a TCP socket to `127.0.0.1:9095`, send one JSON object per line,
read lines back, and `return 0` from `main` to pass or `return 1` to fail. Set a receive
timeout so a missing reply fails the test instead of hanging it.

**Testing your own code directly:** a test does not have to use the runtime. A C or C++ test
may `#include "../src/heap.c"` (or your header and source) and check your functions directly,
and a Python test may import your modules after adding your source folder to `sys.path`.

**Shell:** bash can open a TCP connection itself:

```bash
exec 3<>/dev/tcp/127.0.0.1/9095
printf '%s\n' '{"op":"call_service","service":"/heap_sort","id":"1","args":{"numbers":[2,1]}}' >&3
IFS= read -r -t 5 reply <&3 && [[ $reply == *'"result":true'* || $reply == *'"result": true'* ]]
```

# Your visualizer

A bare starting point for a visualizer of your own runtime, for Mutation Challenge 2. It is
deliberately not a working visualizer: it connects to your runtime, shows whether it is
connected, does one example round trip and gives you an empty canvas. Everything you draw is
yours to write. Nothing in it is graded.

It is an **external client** of your runtime, exactly like your tests: it talks to
`127.0.0.1:9095` with the course's TCP/JSON protocol, so your runtime needs no web server,
WebSocket or browser code. `server.py` uses only the Python 3 standard library, and the page is
plain HTML, CSS and JavaScript: no libraries, nothing from the internet.

### Run it

Your visualizer must start with `make visualizer` while `make run` runs:

```bash
make run          # terminal 1: your runtime; leave it running
make visualizer   # terminal 2: prints the address to open
```

Open `http://127.0.0.1:8367/` in a browser on the same computer and choose your project's page.
In a VS Code container, VS Code forwards the port for you; open the address it shows. The page
says `connected to 127.0.0.1:9095` when it reaches your runtime. Press the example button to see
your runtime's raw reply. `python3 visualizer/server.py --port N` uses another browser port
(never 9090 or 9095). Ctrl-C stops it.

Test it in the course container before the challenge: at the challenge it runs offline with
nothing extra installed.

### What the page does

| Kit | Page | Example round trip |
|---|---|---|
| Project 3 | `static/fk.html` | calls `/param_server/get_param` for `/robot_state_publisher/description_status` |

Each shows the reply as JSON text, exactly as your runtime sent it.

### Extend it

```text
browser page  --HTTP/JSON-->  server.py  --one TCP connection, JSON lines-->  your gateway :9095
```

| File | What it is |
|---|---|
| `server.py` | The bridge. `POST /api/call`, `/api/publish`, `/api/subscribe`; `GET /api/latest?topic=...` (newest message on a topic), `/api/status`. |
| `static/bridge.js` | The browser side: `bridge.call(service, args)`, `bridge.publish(topic, type, msg)`, `bridge.subscribe(topic, type, onMessage)`, `watchConnection(bridge)`. |
| `static/style.css` | Shared styles. |
| `static/<page>.html`, `.js` | Your project's page. |

Look for `EXTEND HERE` comments: they mark where your controls, subscriptions and drawing code
go. The topics, services and message shapes are in your project's spec. To add a page, put its
file in `static/` and add it to `PAGES` in `server.py`.

Subscriptions deliver the **newest** message: a page that polls slower than your runtime
publishes skips messages. If you need every message, keep a history in `Runtime._route` in
`server.py`.

You may change any file here. Your visualizer must keep using only the Python standard library
and plain HTML, CSS and JavaScript: no JavaScript libraries, no Node.js, no matplotlib.

Every submission must include a visualizer that starts with make visualizer. Staff may run it to check your visualizer.

Download the kit for your project (mutation-challenge-2-kit-project1.zip, -project3.zip or -project4.zip) from the Drive folder: https://drive.google.com/drive/folders/1yW-3xTjBdKAULMCQPMl7sPz3LRU6_tan?usp=drive_link
It has two folders, tests/ and visualizer/, and one README.md. Put both folders at the top of your project, next to your Makefile. The visualizer is a minimal starting point that connects to your running code; build your own on top of it.
Add these targets to your Makefile (each command line must start with a tab):
.PHONY: test visualizer
test:
  @python3 tests/run_tests.py $(TESTS)
visualizer:
  python3 visualizer/server.py
Your visualizer may use only the Python standard library and plain browser HTML, CSS and JavaScript. No matplotlib, no Node.js, no JavaScript libraries, nothing loaded from the internet.
Test it yourself before the challenge. The portal checks that the target exists but does not run your visualizer. At the challenge the laptops are offline and nothing extra is installed. If it does not start there, you go without it.