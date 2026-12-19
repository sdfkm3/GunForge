import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ok = True

for sd in ("src", "tests"):
    base = os.path.join(ROOT, sd)
    for dp, _, fns in os.walk(base):
        for fn in fns:
            if not fn.endswith((".cpp", ".hpp")):
                continue
            p = os.path.join(dp, fn)
            text = open(p, encoding="utf-8", errors="replace").read()
            t = re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)
            t = re.sub(r'"(?:\\.|[^"\\])*"', '""', t)
            t = re.sub(r"'(?:\\.|[^'\\])*'", "''", t)
            for a, b in (("{", "}"), ("(", ")"), ("[", "]")):
                if t.count(a) != t.count(b):
                    print(f"[BRACE] {fn}: {a}{b} {t.count(a)}/{t.count(b)}")
                    ok = False
            for m in re.finditer(r'#include\s+"([^"]+)"', text):
                inc = m.group(1)
                cand = [os.path.join(dp, inc), os.path.join(ROOT, "src", inc)]
                tp = os.path.join(ROOT, "third_party")
                for sub in os.listdir(tp):
                    d = os.path.join(tp, sub)
                    if os.path.isdir(d):
                        cand.append(os.path.join(d, inc))
                        for extra in ("src", "rlImGui", "imgui"):
                            cand.append(os.path.join(d, extra, inc))
                if not any(os.path.exists(c) for c in cand):
                    print(f"[INCLUDE] {fn}: missing {inc}")
                    ok = False

print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
