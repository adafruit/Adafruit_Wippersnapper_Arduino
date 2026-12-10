#!/usr/bin/env python3
"""Fail when WipperSnapper tests, with the preprocessor, a name that some CI
target's board variant declares only as a C++ constant.

Board variants often declare pins as constants, not macros:

    static const uint8_t TFT_BACKLIGHT = 21;   // FunHouse pins_arduino.h

The preprocessor can't see those, so on that board:
  - a presence test (`#if defined(TFT_BACKLIGHT)`, `#ifdef`, `#ifndef`) is
    silently false. The fix is the idiom the cores use for LED_BUILTIN: define
    the name to itself in that board's ws_boards.h block,

        #define TFT_BACKLIGHT TFT_BACKLIGHT

    which makes the test fire and keeps the variant's value. Any define of the
    name for that board counts as handled.
  - a value test (a bare `#if TFT_BACKLIGHT`, or `#if X` where X's expansion
    reaches the constant) evaluates the constant as 0. The idiom doesn't help
    there, because a macro isn't re-expanded inside itself; the board needs a
    numeric macro, or the test belongs in C++.

For every arduino-platform in the workflow's job matrices, ci-arduino's
all_platforms.py gives the FQBN and, for ESP32 targets, the arduino-esp32
fork/branch. The script fetches only boards.txt, platform.txt, variants/
(and arduino-pico's lib/**/platform_def.txt -D files) of each core:
  - "owner/branch" targets: a sparse, blobless clone of owner/arduino-esp32
  - other targets: the platform archive of the newest version in the Board
    Manager index (what `arduino-cli core install` installs), from the
    index URLs in ci-arduino's build_platform.py
Then, for every example ci-arduino builds for the target (its .test.skip,
.skip.txt and .test.only rules), it resolves the board's properties:
platform.txt < boards.txt < the boards.local.txt ci-arduino installs for that
example (only in jobs that pass --boards-local-txt), then the FQBN's menu
options or each menu's first option. Examples sharing an overlay are one
configuration. For each, it takes the -D macros of the expanded C++ compile
recipe (recipe.cpp.o.pattern, plus the @response files it names), then reads
the variant headers like the preprocessor would: following #include, and
skipping lines in inactive #if branches (evaluated against those macros and
every #define/#undef so far). That gives the board's macros and its C++
constants (const/constexpr declarations and unscoped enumerators). Last, it
evaluates src/ws_boards.h's #if chain the same way.

Usage:
  check_preproc_consts.py --workflow WF.json|WF.yml --all-platforms ALL_PLATFORMS.py
                          --build-platform BUILD_PLATFORM.py [--cores-dir DIR]
                          [--src src] [--examples examples]
                          [--report OUT.md]

Exit codes: 0 no hazards, 1 hazards found, 2 a target couldn't be resolved
(missing board, variant or core, or a ws_boards.h block that names no board).
With GITHUB_ACTIONS set, hazards are annotated on the WS source line and the
report is appended to $GITHUB_STEP_SUMMARY.
"""
import argparse
import collections
import io
import json
import os
import re
import runpy
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.request
import zipfile

SKIP_SRC_DIRS = {"protos", "nanopb"}
# Macros the toolchain or core config defines that boards.txt doesn't show
ARCH_EXTRA = {"esp32": ["ESP32"], "esp8266": ["ESP8266"]}

errors = []  # resolution problems: exit 2


def error(msg):
    errors.append(msg)
    print("::error::" + msg if os.environ.get("GITHUB_ACTIONS") else "ERROR: " + msg, file=sys.stderr)


def retry(what, fn, attempts=3):
    for attempt in range(1, attempts + 1):
        try:
            return fn()
        except Exception as e:  # network/git hiccups
            if attempt == attempts:
                raise
            print("%s failed (attempt %d): %s" % (what, attempt, e), file=sys.stderr)
            time.sleep(10 * attempt)


# ---------------------------------------------------------------- targets
def load_workflow(path):
    with open(path, encoding="utf-8") as f:
        if path.endswith(".json"):
            return json.load(f)
        import yaml  # only for local runs on the .yml; CI converts with yq
        return yaml.safe_load(f)


def matrix_targets(workflow):
    """{target: boards_local} for every arduino-platform in a job matrix;
    boards_local is True when a job building it passes --boards-local-txt."""
    targets = {}
    for job in workflow.get("jobs", {}).values():
        matrix = (job.get("strategy") or {}).get("matrix") or {}
        if not isinstance(matrix, dict):
            continue
        names = list(matrix.get("arduino-platform") or [])
        names += [i["arduino-platform"] for i in matrix.get("include") or [] if "arduino-platform" in i]
        boards_local = any("--boards-local-txt" in (s.get("run") or "") for s in job.get("steps") or [])
        for t in names:
            targets[t] = targets.get(t, False) or boards_local
    return dict(sorted(targets.items()))


def sketch_folders(examples_dir):
    """Folders holding a .ino, as ci-arduino's test_examples_in_folder() finds them."""
    out = []
    for dp, dns, fns in os.walk(examples_dir):
        dns.sort()
        if any(f.endswith(".ino") for f in fns):
            out.append(dp)
    return sorted(out)


def builds_example(target, folder):
    """ci-arduino's skip rules: .<target>.test.skip, .skip.txt, .*.test.only."""
    if os.path.exists(os.path.join(folder, ".%s.test.skip" % target)):
        return False
    skip_txt = os.path.join(folder, ".skip.txt")
    if os.path.exists(skip_txt) and target in (l.strip() for l in open(skip_txt, encoding="utf-8")):
        return False
    only = [f for f in os.listdir(folder) if f.startswith(".") and f.endswith(".test.only")]
    return not only or (".%s.test.only" % target) in only


# ---------------------------------------------------------------- cores
def fetch_esp32_ref(ref, cores_dir):
    owner, branch = ref.split("/")[0], ref.split("/")[1]
    dest = os.path.join(cores_dir, "git-%s-%s" % (owner, branch))
    if os.path.isfile(os.path.join(dest, "boards.txt")):
        return dest

    def clone():
        shutil.rmtree(dest, ignore_errors=True)
        url = "https://github.com/%s/arduino-esp32.git" % owner
        subprocess.run(["git", "clone", "-q", "--depth", "1", "--filter=blob:none", "--sparse",
                        "-b", branch, url, dest], check=True, timeout=600)
        subprocess.run(["git", "-C", dest, "sparse-checkout", "set", "variants"], check=True, timeout=600)
    retry("clone %s" % ref, clone)
    return dest


_indexes = {}  # url -> parsed index, or None when it couldn't be read


def board_manager_platforms(vendor, arch, build_platform_py):
    """Every vendor:arch platform release in the first Board Manager index (in
    BSP_URLS order) that lists one, as arduino-cli would find it. Indexes are
    read lazily, so an unreachable one only matters if it is needed."""
    text = open(build_platform_py, encoding="utf-8").read()
    block = re.search(r"^BSP_URLS\s*=\s*\((.*?)^\)", text, re.S | re.M).group(1)
    urls = [u for line in block.splitlines() if not line.strip().startswith("#")
            for u in re.findall(r"https?://[^\s,\"]+\.json", line)]
    for url in urls:
        if url not in _indexes:
            try:
                data = retry("index " + url, lambda: urllib.request.urlopen(url, timeout=120).read())
                _indexes[url] = json.loads(data)
            except Exception as e:
                print("::warning::could not read %s: %s" % (url, e), file=sys.stderr)
                _indexes[url] = None
        found = [pl for pkg in (_indexes[url] or {}).get("packages", []) if pkg.get("name") == vendor
                 for pl in pkg.get("platforms", []) if pl.get("architecture") == arch]
        if found:
            return found
    return []


def version_key(v):
    return [int(x) if x.isdigit() else -1 for x in re.split(r"[.\-+]", v)]


def fetch_board_manager(vendor, arch, build_platform_py, cores_dir):
    found = board_manager_platforms(vendor, arch, build_platform_py)
    if not found:
        raise RuntimeError("%s:%s is in no Board Manager index" % (vendor, arch))
    pl = max(found, key=lambda p: version_key(p["version"]))
    dest = os.path.join(cores_dir, "bm-%s-%s-%s" % (vendor, arch, pl["version"]))
    if os.path.isfile(os.path.join(dest, EXTRACTED)):
        return dest
    print("Downloading %s:%s %s (%s bytes)" % (vendor, arch, pl["version"], pl.get("size")), file=sys.stderr)
    with tempfile.TemporaryDirectory() as tmp:
        archive = os.path.join(tmp, pl["archiveFileName"])

        def download():
            with urllib.request.urlopen(pl["url"], timeout=600) as r, open(archive, "wb") as f:
                shutil.copyfileobj(r, f)
        retry("download " + pl["url"], download)
        if zipfile.is_zipfile(archive):
            with zipfile.ZipFile(archive) as zf:
                extract_core_files(zf.namelist(), zf.read, dest)
        else:
            with tarfile.open(archive) as tf:
                members = {m.name: m for m in tf.getmembers() if m.isfile()}
                extract_core_files(list(members), lambda n: tf.extractfile(members[n]).read(), dest)
    open(os.path.join(dest, EXTRACTED), "w").close()
    return dest


EXTRACTED = ".preproc-const-extracted-2"  # bump when extract_core_files() takes more


def extract_core_files(names, read, dest):
    """Write boards.txt, platform.txt, variants/ and lib/**/platform_def.txt
    (arduino-pico's -D response files) of a platform archive to dest."""
    root = min((n[:-len("boards.txt")] for n in names if n.endswith("boards.txt")
                and not n.endswith("/boards.local.txt")), key=len)
    for n in names:
        rel = n[len(root):]
        if n.startswith(root) and not n.endswith("/") and \
                (rel in ("boards.txt", "platform.txt") or rel.startswith("variants/")
                 or (rel.startswith("lib/") and rel.endswith("/platform_def.txt"))):
            out = os.path.join(dest, *rel.split("/"))
            os.makedirs(os.path.dirname(out), exist_ok=True)
            with open(out, "wb") as f:
                f.write(read(n))


# ---------------------------------------------------------------- properties
def read_props(path):
    props = collections.OrderedDict()
    if os.path.isfile(path):
        for line in open(path, encoding="utf-8", errors="replace"):
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                props[k.strip()] = v.strip()
    return props


def overlay_for(target, folder, repo_root):
    """ci-arduino's apply_boards_local_txt() precedence for one example."""
    for p in (os.path.join(folder, ".%s.boards.local.txt" % target),
              os.path.join(folder, "boards.local.txt"),
              os.path.join(repo_root, "boards.local.txt")):
        if os.path.isfile(p):
            return p
    return None


def board_props(core, board, options, overlay, arch):
    """The board's resolved properties: platform.txt < boards.txt (< overlay),
    then the selected (or first-listed) option of every menu, with {x}
    placeholders expanded (unknown ones, like {includes}, to "")."""
    bt = read_props(os.path.join(core, "boards.txt"))
    if overlay:
        bt.update(read_props(overlay))
    if not any(k.startswith(board + ".") for k in bt):
        return None
    props = dict(read_props(os.path.join(core, "platform.txt")))
    props.update({"runtime.platform.path": os.path.abspath(core).replace("\\", "/"),
                  "runtime.ide.version": "10607", "build.arch": arch.upper()})
    menus = collections.OrderedDict()
    prefix = board + "."
    for k, v in bt.items():
        if not k.startswith(prefix):
            continue
        rest = k[len(prefix):]
        if rest.startswith("menu."):
            parts = rest.split(".", 3)
            if len(parts) >= 3:
                menus.setdefault(parts[1], collections.OrderedDict()).setdefault(parts[2], {})
                if len(parts) == 4:
                    menus[parts[1]][parts[2]][parts[3]] = v
        else:
            props[rest] = v
    for menu, opts in menus.items():
        choice = options.get(menu, next(iter(opts)))
        props.update(opts.get(choice, {}))
    for _ in range(12):  # innermost first, so {build.extra_flags.{build.mcu}} works
        new = {k: re.sub(r"\{([\w.]+)\}", lambda m: props.get(m.group(1), ""), v) for k, v in props.items()}
        if new == props:
            break
        props = new
    return props


# ---------------------------------------------------------------- headers
DEF_RE = re.compile(r"^\s*#\s*define\s+([A-Za-z_]\w*)(\([^)]*\))?\s*(.*)$")
INC_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]')
CONST_RE = re.compile(
    r"^\s*(?:extern\s+)?(?:static\s+)?(?:inline\s+)?(?:const|constexpr)\s+"
    r"(?:volatile\s+)?[\w:<>]+(?:\s*\*)?\s+(?:const\s+)?([A-Za-z_]\w*)\s*(?:=|\[|;|\{)")
CONST_MULTI_RE = re.compile(r"^\s*(?:static\s+)?(?:const|constexpr)\s+[\w:]+\s+(.+);")
UNDEF_RE = re.compile(r"^\s*#\s*undef\s+([A-Za-z_]\w*)")
ENUM_RE = re.compile(r"(?:^|[;{}\s])enum\b(?!\s+(?:class|struct)\b)")
SCOPED_ENUM_RE = re.compile(r"(?:^|[;{}\s])enum\s+(?:class|struct)\b")


def enumerators(body):
    """Unscoped enumerator names in an enum body (the text between its braces)."""
    names = []
    for item in body.split(","):
        nm = item.split("=")[0].strip()
        if re.fullmatch(r"[A-Za-z_]\w*", nm):
            names.append(nm)
    return names


def scan_header(path, core, seen, macros, consts, depth=0):
    """Collect the #defines and C++ constants/enumerators a variant header and
    the headers it includes (from the variant or variants/ directory) declare,
    following its #if/#ifdef/#else/#endif against `macros` (the target's build
    macros, updated by every active #define and #undef). Lines in inactive
    branches are skipped, as the preprocessor would."""
    path = os.path.normpath(path)
    if path in seen or depth > 8 or not os.path.isfile(path):
        return
    seen.add(path)
    rel = os.path.relpath(path, core).replace("\\", "/")
    conds = CondStack(macros, lambda where, e: warn_unevaluated(rel, where, e))
    enum_buf = None  # text of an enum declaration spanning several lines
    for ln, line in logical_lines(path):
        if enum_buf is not None:
            enum_buf += " " + line
            if "}" in enum_buf:
                for nm in enumerators(enum_buf.split("{", 1)[1].split("}", 1)[0]):
                    consts.setdefault(nm, ("%s:%d" % (rel, enum_ln), "enum " + nm))
                enum_buf = None
            continue
        if conds.feed(line, ln) or not conds.active:
            continue
        m = DEF_RE.match(line)
        if m:
            macros[m.group(1)] = ("%s:%d" % (rel, ln), m.group(3).strip())
            continue
        m = UNDEF_RE.match(line)
        if m:
            macros.pop(m.group(1), None)
            continue
        m = INC_RE.match(line)
        if m:
            for c in (os.path.join(os.path.dirname(path), m.group(1)), os.path.join(core, "variants", m.group(1))):
                if os.path.isfile(c):
                    scan_header(c, core, seen, macros, consts, depth + 1)
                    break
            continue
        if SCOPED_ENUM_RE.search(line):
            continue  # enum class X { A }: A is X::A, not a bare name
        m = ENUM_RE.search(line)
        if m and not re.match(r"^[^{]*;\s*$", line[m.end():]):  # skip `enum X : uint8_t;`
            enum_buf, enum_ln = line[m.end():], ln
            if "}" in enum_buf and "{" in enum_buf:
                for nm in enumerators(enum_buf.split("{", 1)[1].split("}", 1)[0]):
                    consts.setdefault(nm, ("%s:%d" % (rel, ln), "enum " + nm))
                enum_buf = None
            continue
        m = CONST_RE.match(line)
        if m:
            consts.setdefault(m.group(1), (rel, line.strip()))
            m2 = CONST_MULTI_RE.match(line)  # static const uint8_t A = 1, B = 2;
            if m2 and "," in m2.group(1) and "(" not in m2.group(1):
                for part in m2.group(1).split(","):
                    nm = part.split("=")[0].strip().split("[")[0].strip()
                    if re.fullmatch(r"[A-Za-z_]\w*", nm):
                        consts.setdefault(nm, (rel, line.strip()))


# ---------------------------------------------------------------- WS sources
COND_RE = re.compile(r"^\s*#\s*(if|elif|ifdef|ifndef)\b(.*)$")
DEFINED_RE = re.compile(r"defined\s*\(?\s*([A-Za-z_]\w*)")
IDENT_RE = re.compile(r"\b([A-Za-z_]\w*)\b")


def logical_lines(path):
    """(line number, text) with continuations joined and comments removed."""
    text = open(path, encoding="utf-8", errors="replace").read()
    # Block comments go first (keeping their newlines, so line numbers hold)
    text = re.sub(r"/\*.*?\*/", lambda m: " " + "\n" * m.group(0).count("\n"), text, flags=re.S)
    lines = text.splitlines()
    i = 0
    while i < len(lines):
        ln, full = i + 1, lines[i]
        while full.rstrip().endswith("\\") and i + 1 < len(lines):
            i += 1
            full = full.rstrip()[:-1] + " " + lines[i]
        yield ln, full.split("//")[0]
        i += 1


def preprocessor_checks(src_dir, repo_root):
    """name -> [(path, line, text, kind)] for every name a WS #if/#ifdef/#ifndef
    tests. kind is "presence" (defined(X), #ifdef, #ifndef) or "value" (a bare
    X in #if/#elif, which the preprocessor evaluates as X's expansion)."""
    checks = collections.defaultdict(list)
    for dp, dns, fns in os.walk(src_dir):
        dns[:] = sorted(d for d in dns if d not in SKIP_SRC_DIRS)
        for fn in sorted(fns):
            if not fn.endswith((".h", ".hpp", ".c", ".cpp", ".ino")):
                continue
            p = os.path.join(dp, fn)
            rel = os.path.relpath(p, repo_root).replace("\\", "/")
            for ln, body in logical_lines(p):
                m = COND_RE.match(body)
                if not m:
                    continue
                kind, expr = m.group(1), m.group(2)
                names = set()
                if kind in ("ifdef", "ifndef"):
                    names.update((n, "presence") for n in expr.split()[:1])
                else:
                    names.update((n, "presence") for n in DEFINED_RE.findall(expr))
                    bare = re.sub(r"defined\s*\(?\s*[A-Za-z_]\w*\s*\)?", " ", expr)
                    bare = re.sub(r"__has_include\s*\(.*?\)", " ", bare)
                    names.update((n, "value") for n in IDENT_RE.findall(bare) if not re.fullmatch(r"\d\w*", n))
                for nm, how in sorted(names):
                    checks[nm].append((rel, ln, body.strip(), how))
    return checks


def presence_blind(nm, d):
    """`defined(nm)` is false on this target although nm is a C++ constant."""
    return nm in d["consts"] and nm not in d["macros"]


def value_blind(nm, d):
    """The C++ constants a bare `#if nm` reaches on this target. The
    preprocessor evaluates each as 0: either no macro covers it, or it is a
    macro defined to itself (`#define X X`), which isn't re-expanded."""
    found = set()

    def walk(tok, stack):
        if tok in d["macros"] and tok not in stack:
            val = re.sub(r"defined\s*\(?\s*[A-Za-z_]\w*\s*\)?", " ", str(d["macros"][tok][1]))
            for t in IDENT_RE.findall(val):
                walk(t, stack | {tok})
        elif tok in d["consts"]:
            found.add(tok)
    walk(nm, frozenset())
    return sorted(found)


# ---------------------------------------------------------------- conditionals
def expand(expr, known, seen=frozenset()):
    """Macro-expand an #if expression: defined(X) -> 1/0, macros -> their
    expansion (a macro is not re-expanded inside itself), and any identifier
    left over -> 0, as in C."""
    expr = re.sub(r"defined\s*\(\s*([A-Za-z_]\w*)\s*\)|defined\s+([A-Za-z_]\w*)",
                  lambda m: " 1 " if (m.group(1) or m.group(2)) in known else " 0 ", expr)

    def ident(m):
        nm = m.group(1)
        if nm in known and nm not in seen:
            return " (%s) " % expand(str(known[nm][1]) or "0", known, seen | {nm})
        return " 0 "
    return re.sub(r"\b([A-Za-z_]\w*)\b", ident, expr)


def eval_cond(kind, expr, known):
    """Evaluate a #if/#ifdef/#ifndef against `known` macros; raises if it can't."""
    expr = expr.strip()
    if kind == "ifdef":
        return expr.split()[0] in known
    if kind == "ifndef":
        return expr.split()[0] not in known
    e = expand(expr, known)
    e = re.sub(r"\b(0[xX][0-9a-fA-F]+|\d+)[uUlL]+\b", r"\1", e)
    e = e.replace("&&", " and ").replace("||", " or ")
    e = re.sub(r"!(?!=)", " not ", e)
    e = re.sub(r"(?<![<>=!])/(?!/)", "//", e)  # C integer division
    return bool(eval(e, {"__builtins__": {}}))  # noqa: S307 - operators and ints only


class CondStack:
    """Tracks #if/#ifdef/#ifndef/#elif/#else/#endif nesting against a `known`
    macro dict, so callers can skip lines in inactive branches. A condition
    that can't be evaluated is passed to on_error(line number, exception),
    whose return value (or exception) decides."""

    def __init__(self, known, on_error):
        self.known, self.on_error, self.stack = known, on_error, []  # [active, taken, parent]

    @property
    def active(self):
        return all(s[0] for s in self.stack)

    def _eval(self, kind, expr, ln):
        try:
            return eval_cond(kind, expr, self.known)
        except Exception as e:  # unknown operator, function-like macro, __has_include...
            return self.on_error(ln, e)

    def feed(self, line, ln):
        """Process `line` if it is a conditional directive; return whether it was."""
        m = COND_RE.match(line)
        if m:
            kind, expr = m.group(1), m.group(2)
            if kind in ("if", "ifdef", "ifndef"):
                parent = self.active
                act = parent and self._eval(kind, expr, ln)
                self.stack.append([act, act, parent])
            elif self.stack:
                top = self.stack[-1]
                act = top[2] and not top[1] and self._eval("if", expr, ln)
                top[0], top[1] = act, top[1] or act
            return True
        if re.match(r"^\s*#\s*else\b", line):
            if self.stack:
                top = self.stack[-1]
                top[0], top[1] = top[2] and not top[1], True
            return True
        if re.match(r"^\s*#\s*endif\b", line):
            if self.stack:
                self.stack.pop()
            return True
        return False


_warned = set()


def warn_unevaluated(rel, ln, e):
    """A variant #if this script can't evaluate: keep the branch, like before."""
    if (rel, ln) not in _warned:
        _warned.add((rel, ln))
        print("::warning::%s:%d: can't evaluate this #if (%s); treating it as true" % (rel, ln, e), file=sys.stderr)
    return True


# ---------------------------------------------------------------- ws_boards.h
def ws_board_defines(ws_boards_h, known_in):
    """(defines ws_boards.h makes for a target, every macro defined after it,
    whether it reached the final #else, i.e. no board identified)."""
    known = dict(known_in)

    def fail(ln, e):
        raise RuntimeError("ws_boards.h:%d: can't evaluate this #if: %s" % (ln, e))
    conds = CondStack(known, fail)
    out, hit_else = {}, False
    for ln, line in logical_lines(ws_boards_h):
        if conds.feed(line, ln):
            # the board chain's #else (inside the include guard) taken: no board matched
            if re.match(r"^\s*#\s*else\b", line) and len(conds.stack) == 2 and conds.active:
                hit_else = True
            continue
        if not conds.active:
            continue
        m = DEF_RE.match(line)
        if m:
            out[m.group(1)] = known[m.group(1)] = ("ws_boards.h:%d" % ln, m.group(3).strip())
            continue
        m = UNDEF_RE.match(line)
        if m:
            out.pop(m.group(1), None)
            known.pop(m.group(1), None)
    return out, known, hit_else


# ---------------------------------------------------------------- main
def resolve_target(label, fqbn, arch, board, options, key, core, overlay, examples, ws_boards_h, per_target):
    """Resolve one target configuration's macros, constants and ws_boards.h
    defines into per_target[label]; report an error when it can't."""
    props = board_props(core, board, options, overlay, arch)
    if props is None:
        error("%s: board %s is not in %s/boards.txt" % (label, board, key))
        return
    variant = props.get("build.variant", "")
    vdir = os.path.join(core, "variants", variant)
    headers = [h for h in ("pins_arduino.h", "variant.h") if os.path.isfile(os.path.join(vdir, h))]
    if not variant or not headers:
        error("%s: no pins_arduino.h or variant.h in variants/%s of %s" % (label, variant, key))
        return
    # Command-line macros first: the variant's #if blocks are evaluated against them.
    # They come from the C++ compile recipe, plus the @response files it names.
    macros, consts, seen = {}, {}, set()
    flags = props.get("recipe.cpp.o.pattern") or " ".join(v for k, v in props.items() if k.startswith("build."))
    for rf in re.findall(r'@"?([^"\s]+)', flags):
        if os.path.isfile(rf):
            flags += " " + open(rf, encoding="utf-8", errors="replace").read()
    for m in re.finditer(r"-D\s*([A-Za-z_]\w*)(?:=(\S+))?", flags):
        macros.setdefault(m.group(1), ("boards.txt", (m.group(2) or "1").strip("'\"")))
    if props.get("build.board"):
        macros.setdefault("ARDUINO_" + props["build.board"], ("boards.txt build.board", "1"))
    macros.setdefault("ARDUINO_ARCH_" + (props.get("build.arch") or arch).upper(), ("platform", "1"))
    for extra in ARCH_EXTRA.get(arch, []):
        macros.setdefault(extra, ("platform", "1"))
    build_macros = sorted(k for k, v in macros.items() if v[0] == "boards.txt")
    for h in headers:
        scan_header(os.path.join(vdir, h), core, seen, macros, consts)
    try:
        ws, macros, hit_else = ws_board_defines(ws_boards_h, macros)
    except RuntimeError as e:
        error("%s: %s" % (label, e))
        return
    if hit_else or "BOARD_ID" not in ws:
        error("%s: ws_boards.h names no board for it (ARDUINO_%s, -D: %s)"
              % (label, props.get("build.board"), " ".join(build_macros)))
        return
    # macros: everything defined once ws_boards.h is through (build, variant, ws_boards.h)
    per_target[label] = dict(fqbn=fqbn, core=key, variant=variant, overlay=overlay, examples=examples,
                             board_id=ws["BOARD_ID"][1], macros=macros, consts=consts, ws=ws)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--workflow", required=True)
    ap.add_argument("--all-platforms", required=True)
    ap.add_argument("--build-platform", required=True)
    ap.add_argument("--cores-dir", default=os.path.join(tempfile.gettempdir(), "preproc-const-cores"))
    ap.add_argument("--src", default="src")
    ap.add_argument("--examples", default="examples")
    ap.add_argument("--report")
    args = ap.parse_args()

    repo_root = os.path.dirname(os.path.abspath(args.src))
    os.makedirs(args.cores_dir, exist_ok=True)
    platforms = runpy.run_path(args.all_platforms)["ALL_PLATFORMS"]
    ws_boards_h = os.path.join(args.src, "ws_boards.h")

    cores = {}
    per_target = {}
    for target, boards_local in matrix_targets(load_workflow(args.workflow)).items():
        entry = platforms.get(target)
        if entry is None:
            error("%s is in a build matrix but not in ALL_PLATFORMS" % target)
            continue
        fqbn = entry[0]
        vendor, arch, rest = fqbn.split(":", 2)
        board, _, opts = rest.partition(":")
        options = dict(o.split("=", 1) for o in opts.split(",") if "=" in o)
        ref = entry[2] if len(entry) > 2 and isinstance(entry[2], str) and "/" in entry[2] else None
        key = ref or "%s:%s" % (vendor, arch)
        if key not in cores:
            try:
                cores[key] = (fetch_esp32_ref(ref, args.cores_dir) if ref
                              else fetch_board_manager(vendor, arch, args.build_platform, args.cores_dir))
            except Exception as e:
                error("can't fetch the core %s: %s" % (key, e))
                cores[key] = None
        core = cores[key]
        if core is None:
            continue
        # One configuration per distinct boards.local.txt among the examples
        # ci-arduino builds for this target (none unless the job asks for it)
        configs = collections.OrderedDict()
        for folder in sketch_folders(args.examples):
            if builds_example(target, folder):
                overlay = overlay_for(target, folder, repo_root) if boards_local else None
                configs.setdefault(overlay, []).append(os.path.basename(folder))
        if not configs:
            print("::warning::%s builds no example; not checked" % target, file=sys.stderr)
        for overlay, examples in configs.items():
            label = target if len(configs) == 1 else "%s (%s)" % (target, "+".join(examples))
            resolve_target(label, fqbn, arch, board, options, key, core, overlay, examples,
                           ws_boards_h, per_target)

    checks = preprocessor_checks(args.src, repo_root)
    # hazards: (name, kind, {target: [C++ constants the test can't see]})
    hazards = []
    for nm in sorted(checks):
        kinds = {how for _, _, _, how in checks[nm]}
        if "presence" in kinds:
            blind = {t: [nm] for t, d in per_target.items() if presence_blind(nm, d)}
            if blind:
                hazards.append((nm, "presence", blind))
        if "value" in kinds:
            blind = {t: c for t, d in per_target.items() for c in [value_blind(nm, d)] if c}
            if blind:
                hazards.append((nm, "value", blind))

    # ------------------------------------------------------------ report
    gha = bool(os.environ.get("GITHUB_ACTIONS"))
    out = io.StringIO()
    out.write("## Preprocessor checks on board-variant C++ constants\n\n")
    if hazards:
        out.write("**%d preprocessor test(s) depend on a name that is only a C++ constant on some CI target, "
                  "so the preprocessor can't see it there.**\n\n"
                  "- Presence tests (`defined(X)`, `#ifdef X`, `#ifndef X`) are always false. Fix: add "
                  "`#define X X` to that board's block in `src/ws_boards.h` (the core's `LED_BUILTIN` idiom).\n"
                  "- Value tests (a bare `X` in `#if`) evaluate the constant as 0, and `#define X X` doesn't "
                  "help, because a macro isn't re-expanded inside itself. Fix: give the board a numeric macro, "
                  "or test the value in C++ (`if (X)` or `if constexpr`).\n\n" % len(hazards))
        for nm, how, blind in hazards:
            out.write("### `%s` (%s test)\n\n" % (nm, how))
            for t, cs in blind.items():
                d = per_target[t]
                for c in cs:
                    out.write("- `%s` (%s, variant `%s`): `%s`: `%s`%s\n"
                              % (t, d["board_id"], d["variant"], d["consts"][c][0], d["consts"][c][1],
                                 "" if c == nm else " (reached through `%s`'s expansion)" % nm))
            out.write("\nTested at:\n\n")
            for rel, ln, txt, k in checks[nm]:
                if k == how:
                    out.write("- `%s:%d`: `%s`\n" % (rel, ln, txt))
            out.write("\n")
    else:
        out.write("No hazards: no name WipperSnapper tests with the preprocessor depends on a board-variant "
                  "C++ constant, in all %d target configurations.\n\n" % len(per_target))
    if errors:
        out.write("### Targets that couldn't be resolved\n\n" + "".join("- %s\n" % e for e in errors) + "\n")
    out.write("<details><summary>%d target configurations checked</summary>\n\n| target | BOARD_ID | core | "
              "variant | examples | boards.local.txt |\n|---|---|---|---|---|---|\n" % len(per_target))
    for t, d in per_target.items():
        ov = os.path.relpath(d["overlay"], repo_root).replace("\\", "/") if d["overlay"] else ""
        out.write("| %s | %s | %s | %s | %s | %s |\n" % (t, d["board_id"].strip('"'), d["core"], d["variant"],
                                                         ", ".join(d["examples"]), ov))
    out.write("\n</details>\n")
    report = out.getvalue()

    print(report)
    for path in filter(None, (args.report, os.environ.get("GITHUB_STEP_SUMMARY"))):
        with open(path, "a", encoding="utf-8") as f:
            f.write(report)
    for nm, how, blind in hazards:
        where = ", ".join(sorted(blind))
        if how == "presence":
            msg = ("%s is only a C++ constant on %s, so this presence test is always false there. "
                   "Add `#define %s %s` to the board's ws_boards.h block." % (nm, where, nm, nm))
        else:
            consts = sorted({c for cs in blind.values() for c in cs})
            msg = ("On %s, `#if %s` reaches the C++ constant(s) %s, which the preprocessor evaluates as 0 "
                   "(`#define X X` doesn't help here). Use a numeric macro, or test it in C++."
                   % (where, nm, ", ".join(consts)))
        for rel, ln, _, k in checks[nm]:
            if k != how:
                continue
            if gha:
                print("::error file=%s,line=%d,title=Preprocessor test on a C++ constant::%s" % (rel, ln, msg))
            else:
                print("%s:%d: %s" % (rel, ln, msg))
    if errors:
        return 2
    return 1 if hazards else 0


if __name__ == "__main__":
    sys.exit(main())
