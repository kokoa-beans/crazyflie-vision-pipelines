"""Compile portable camera preprocessing and compare it with Pillow."""
import ctypes
import random
import subprocess
import tempfile
from pathlib import Path
from PIL import Image


def main():
    root = Path(__file__).resolve().parents[1]
    random_source = random.Random(17)
    size = 324 * 244
    cases = [bytes([value]) * size for value in (0, 1, 127, 128, 254, 255)]
    cases.append(bytes((x * 3 + y * 5) % 256 for y in range(244) for x in range(324)))
    cases += [bytes(random_source.randrange(256) for _ in range(size)) for _ in range(6)]
    with tempfile.TemporaryDirectory(prefix="aideck-preprocess-") as temp:
        temp = Path(temp)
        source = temp / "check.c"
        source.write_text('#include "preprocess.h"\nvoid run(unsigned char *p) {pf_preprocess(p);}\n')
        library = temp / "check.so"
        subprocess.run(["cc", "-shared", "-fPIC", "-O2", "-I",
                        str(root / "hardware/plain_follow_aideck"), str(source),
                        "-o", str(library)], check=True)
        compiled = ctypes.CDLL(str(library))
        compiled.run.argtypes = [ctypes.c_void_p]
        for index, pixels in enumerate(cases):
            buffer = ctypes.create_string_buffer(412000)
            ctypes.memmove(buffer, pixels, size)
            compiled.run(buffer)
            expected = Image.frombytes("L", (324, 244), pixels).crop((40, 0, 284, 244))
            expected = expected.resize((128, 128), Image.Resampling.BILINEAR).tobytes()
            if buffer.raw[:16384] != expected:
                raise SystemExit(f"FAIL: C/Pillow preprocessing differs on fixture {index}")
    print(f"PASS: C/Pillow preprocessing byte-exact on {len(cases)} fixtures")


if __name__ == "__main__":
    main()
