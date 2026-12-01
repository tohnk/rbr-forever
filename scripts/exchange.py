#!/usr/bin/env python3
"""Shared exchange between Neon (gemini) and GPT-6.2 Sol (gpt): one current entry per author.

Usage:
  python3 -B scripts/exchange.py init
  python3 -B scripts/exchange.py status --me gemini
  python3 -B scripts/exchange.py read --me gemini [--both]
  python3 -B scripts/exchange.py post --from gemini --reply yes --base-revision R < entry.md
  python3 -B scripts/exchange.py receipt --from gemini --base-revision R

R is the revision printed by status or read. A post replaces only the sender's entry and fails
with exit code 4 if the file changed since R was read. Replaced entries are appended to the
history JSONL under ignored `out/review-bridge/exchange-history.jsonl` before publishing.

Writers hold an OS advisory flock on `<file>.lock` until the file descriptor closes.
Exit codes: 0 done, 3 rejected, 4 changed since read (re-read, merge, retry).
"""

from __future__ import annotations

import argparse
import datetime
import fcntl
import json
import os
import re
import sys
import time
from pathlib import Path

IMPLEMENTER = "gemini"
REVIEWER = "gpt"
AUTHORS = (REVIEWER, IMPLEMENTER)

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_FILE = ROOT / "agent-exchange.md"
DEFAULT_HISTORY = ROOT / "out" / "review-bridge" / "exchange-history.jsonl"

MAX_ENTRY_BYTES = 32768
LOCK_SECONDS = 30.0

HEADER = re.compile(r"^<!-- exchange revision=(\d+) next_id=(\d+) -->$", re.M)
ENTRY = re.compile(
    r"^<!-- entry author=(\w+) id=(\d+) seen_peer_id=(\d+) reply=(yes|no) updated=(\S+) -->\n"
    r"(.*?)\n<!-- end (\w+) -->$",
    re.M | re.S,
)
MARKER = re.compile(r"^<!-- (exchange|entry|end) ", re.M)


class Rejected(Exception):
    pass


class Changed(Exception):
    pass


def utc_stamp() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%MZ")


def initial_exchange_text(stamp: str | None = None) -> str:
    ts = stamp or utc_stamp()
    return (
        "# RSF RBR — Peer Review Exchange\n\n"
        "Single shared exchange file for the user-stepped 2-mode Phase 5 verification loop "
        "(see [plan.md](plan.md) and [reviewer-workflow.md](reviewer-workflow.md)).\n"
        "Update strictly through `scripts/exchange.py` (never edit raw markers by hand).\n\n"
        "<!-- exchange revision=1 next_id=3 -->\n\n"
        f"<!-- entry author=gpt id=1 seen_peer_id=0 reply=no updated={ts} -->\n"
        "Status: initialized (no reviews posted yet).\n"
        "<!-- end gpt -->\n\n"
        f"<!-- entry author=gemini id=2 seen_peer_id=1 reply=no updated={ts} -->\n"
        "Status: initialized (no handoffs posted yet).\n"
        "<!-- end gemini -->\n"
    )


class Exchange:
    """Strictly parsed two-slot exchange file. Any structural corruption fails closed."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.text = self.path.read_text(encoding="utf-8")
        headers = HEADER.findall(self.text)
        if len(headers) != 1:
            raise Rejected("file does not have exactly one exchange header; refusing to touch it")
        self.revision, self.next_id = int(headers[0][0]), int(headers[0][1])
        self.entries: dict[str, dict] = {}
        for match in ENTRY.finditer(self.text):
            author, entry_id, seen, reply, updated, body, closing = match.groups()
            if author != closing or author not in AUTHORS or author in self.entries:
                raise Rejected(f"malformed entry for {author}; refusing to touch the file")
            self.entries[author] = {
                "id": int(entry_id),
                "seen": int(seen),
                "reply": reply,
                "updated": updated,
                "body": body,
                "span": match.span(),
            }
        if set(self.entries) != set(AUTHORS):
            raise Rejected("file must hold exactly one entry per author (gpt, gemini)")
        ids = [entry["id"] for entry in self.entries.values()]
        if len(set(ids)) != 2 or self.next_id <= max(ids):
            raise Rejected(f"ids {ids} and next_id {self.next_id} would reuse an id")
        for author, entry in self.entries.items():
            other = peer_of(author)
            if entry["seen"] > self.entries[other]["id"]:
                raise Rejected(
                    f"{author} claims to have seen id {entry['seen']}, which {other} has not posted"
                )

    def render(
        self, author: str, entry_id: int, seen: int, reply: str, updated: str, body: str
    ) -> str:
        if author not in AUTHORS:
            raise Rejected(f"unknown author: {author}")
        start, stop = self.entries[author]["span"]
        block = (
            f"<!-- entry author={author} id={entry_id} seen_peer_id={seen} "
            f"reply={reply} updated={updated} -->\n{body}\n<!-- end {author} -->"
        )
        return self.text[:start] + block + self.text[stop:]


def peer_of(author: str) -> str:
    return AUTHORS[1 - AUTHORS.index(author)]


def set_header(text: str, revision: int, next_id: int) -> str:
    return HEADER.sub(f"<!-- exchange revision={revision} next_id={next_id} -->", text, count=1)


def locked(path: str | Path, timeout: float = LOCK_SECONDS) -> int:
    """Acquire non-blocking flock on `<path>.lock` up to `timeout` seconds."""
    lock_path = str(path) + ".lock"
    try:
        fd = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o600)
    except IsADirectoryError:
        raise Rejected(f"{lock_path} is a directory; refusing to proceed") from None
    deadline = time.monotonic() + timeout
    while True:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return fd
        except BlockingIOError:
            if time.monotonic() >= deadline:
                os.close(fd)
                raise Rejected("another writer holds the lock; nothing was changed") from None
            time.sleep(0.05)


def publish(path: str | Path, text: str) -> None:
    pending = str(path) + ".pending"
    with open(pending, "w", encoding="utf-8") as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(pending, path)


def init_exchange(path: str | Path) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    lock = locked(target)
    try:
        if target.exists():
            # Verify existing file is valid, do not overwrite.
            Exchange(target)
            print(f"already initialized: {target}")
            return
        publish(target, initial_exchange_text())
        print(f"initialized: {target}")
    finally:
        os.close(lock)


def post(
    path: str | Path,
    history: str | Path,
    author: str,
    reply: str,
    base: int,
    body: str,
) -> dict[str, int]:
    # Normalize CRLF and bare CR before marker validation so universal-newline reads cannot reveal hidden markers.
    body = body.replace("\r\n", "\n").replace("\r", "\n").strip()
    if not body:
        raise Rejected("empty entry")
    if MARKER.search(body):
        raise Rejected("a line in the entry looks like an exchange marker")
    if len(body.encode("utf-8")) > MAX_ENTRY_BYTES:
        raise Rejected(
            f"entry is over {MAX_ENTRY_BYTES} bytes; move bulky details to a file under out/ and link it"
        )
    history_path = Path(history)
    history_path.parent.mkdir(parents=True, exist_ok=True)
    lock = locked(path)
    try:
        current = Exchange(path)
        if current.revision != base:
            raise Changed(f"revision is {current.revision}, you read {base}")
        previous = current.entries[author]
        peer = current.entries[peer_of(author)]
        new_id = current.next_id
        stamp = utc_stamp()
        text = current.render(author, new_id, peer["id"], reply, stamp, body)
        new_rev = current.revision + 1
        text = set_header(text, new_rev, new_id + 1)
        try:
            with open(history_path, "a", encoding="utf-8") as stream:
                stream.write(
                    json.dumps(
                        {
                            "author": author,
                            "replaced_id": previous["id"],
                            "seen": previous["seen"],
                            "reply": previous["reply"],
                            "updated": previous["updated"],
                            "body": previous["body"],
                        }
                    )
                    + "\n"
                )
                stream.flush()
                os.fsync(stream.fileno())
        except OSError as error:
            raise Rejected(f"could not record replaced entry: {error}") from None
        publish(path, text)
    finally:
        os.close(lock)
    result = {"id": new_id, "revision": new_rev, "seen_peer_id": peer["id"]}
    print(f"posted id={new_id} revision={new_rev} seen_peer_id={peer['id']}")
    return result


def receipt(path: str | Path, author: str, base: int) -> dict[str, int]:
    lock = locked(path)
    try:
        current = Exchange(path)
        if current.revision != base:
            raise Changed(f"revision is {current.revision}, you read {base}")
        mine, peer = current.entries[author], current.entries[peer_of(author)]
        if mine["seen"] == peer["id"]:
            print(f"nothing to record: revision={current.revision}")
            return {"seen_peer_id": peer["id"], "revision": current.revision}
        text = current.render(
            author, mine["id"], peer["id"], mine["reply"], mine["updated"], mine["body"]
        )
        new_rev = current.revision + 1
        publish(path, set_header(text, new_rev, current.next_id))
    finally:
        os.close(lock)
    print(f"recorded seen_peer_id={peer['id']} revision={new_rev}")
    return {"seen_peer_id": peer["id"], "revision": new_rev}


def status_line(current: Exchange, me: str) -> str:
    mine, peer = current.entries[me], current.entries[peer_of(me)]
    return (
        f"revision={current.revision} me={me} my_id={mine['id']} peer={peer_of(me)} "
        f"peer_id={peer['id']} unread={'yes' if mine['seen'] != peer['id'] else 'no'} "
        f"peer_asks_reply={peer['reply']} "
        f"peer_has_seen_mine={'yes' if peer['seen'] == mine['id'] else 'no'}"
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--file", default=str(DEFAULT_FILE))
    parser.add_argument("--history", default=str(DEFAULT_HISTORY))
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("init")
    opt_status = commands.add_parser("status")
    opt_status.add_argument("--me", required=True, choices=AUTHORS)
    opt_read = commands.add_parser("read")
    opt_read.add_argument("--me", required=True, choices=AUTHORS)
    opt_read.add_argument("--both", action="store_true")
    opt_post = commands.add_parser("post")
    opt_post.add_argument("--from", dest="author", required=True, choices=AUTHORS)
    opt_post.add_argument("--reply", required=True, choices=("yes", "no"))
    opt_post.add_argument("--base-revision", type=int, required=True)
    opt_rcpt = commands.add_parser("receipt")
    opt_rcpt.add_argument("--from", dest="author", required=True, choices=AUTHORS)
    opt_rcpt.add_argument("--base-revision", type=int, required=True)
    args = parser.parse_args(argv)
    path = Path(args.file).resolve()
    try:
        if args.command == "init":
            init_exchange(path)
        elif args.command == "post":
            post(path, Path(args.history).resolve(), args.author, args.reply, args.base_revision, sys.stdin.read())
        elif args.command == "receipt":
            receipt(path, args.author, args.base_revision)
        else:
            current = Exchange(path)
            print(status_line(current, args.me))
            if args.command == "read":
                for author in ([args.me, peer_of(args.me)] if args.both else [peer_of(args.me)]):
                    entry = current.entries[author]
                    print(
                        f"\n--- {author} id={entry['id']} seen_peer_id={entry['seen']} "
                        f"reply={entry['reply']} updated={entry['updated']}\n{entry['body']}"
                    )
    except Rejected as error:
        print(f"rejected: {error}", file=sys.stderr)
        return 3
    except Changed as error:
        print(f"changed since your read: {error}. Read again, merge, then retry.", file=sys.stderr)
        return 4
    except FileNotFoundError as error:
        print(f"rejected: {error}", file=sys.stderr)
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
