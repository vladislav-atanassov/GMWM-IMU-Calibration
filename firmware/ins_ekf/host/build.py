"""Build the PC replay of external/stm32_ekf's EKF in one of its variants.

    python firmware/ins_ekf/host/build.py <variant> <out.exe> [--model-dir DIR] [-D NAME=VALUE ...]

original  the filter as it is in external/stm32_ekf, unmodified
fixed     with patches/01-fixes.patch
gyro      with 01 and patches/02-gyro-model.patch, the gyro error model integrated
          by the GMWM procedure; --model-dir holds the gyro_model.h it compiles in,
          as matlab/ins_ekf/+ins_ekf/write_gyro_model.m writes it

-D passes compile-time settings, as the firmware takes its yaw: EKF_TILT_SD_DEG and
EKF_YAW_SD_DEG in the patched variants.

The filter's two files are copied next to the output, patched there with git apply, and
compiled with the replay and the CMSIS-DSP sources the filter calls. The submodule itself is
never modified.
"""
import argparse
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
UPSTREAM = ROOT / "external" / "stm32_ekf"
HOST = Path(__file__).resolve().parent
PATCHES = {"original": [], "fixed": ["01-fixes.patch"], "gyro": ["01-fixes.patch", "02-gyro-model.patch"]}
DSP = ["MatrixFunctions/arm_mat_init_f32.c", "MatrixFunctions/arm_mat_trans_f32.c",
       "MatrixFunctions/arm_mat_mult_f32.c", "MatrixFunctions/arm_mat_add_f32.c",
       "MatrixFunctions/arm_mat_sub_f32.c", "MatrixFunctions/arm_mat_inverse_f32.c",
       "QuaternionMathFunctions/arm_quaternion_normalize_f32.c", "SupportFunctions/arm_fill_f32.c"]


def build(variant: str, out: Path, model_dir: Path | None = None, defines: list[str] = ()) -> Path:
    out = out.resolve()
    src = out.parent / (out.stem + "_src")
    for rel in ("Core/Src/ekf_imp.c", "Core/Inc/ekf_if.h"):
        (src / rel).parent.mkdir(parents=True, exist_ok=True)
        # With LF line endings, as the patches have, whatever line endings git checked out
        (src / rel).write_bytes((UPSTREAM / rel).read_bytes().replace(b"\r\n", b"\n"))
    for patch in PATCHES[variant]:
        subprocess.run(["git", "apply", "-p1", str(HOST.parent / "patches" / patch)], cwd=src, check=True)
    dsp = UPSTREAM / "Drivers/CMSIS/DSP"
    cmd = ["gcc", "-std=gnu11", "-O2", "-D__GNUC_PYTHON__", f"-I{HOST / 'stubs'}", f"-I{src / 'Core/Inc'}", f"-I{src / 'Core/Src'}",
           f"-I{UPSTREAM / 'Core/Inc'}", f"-I{UPSTREAM / 'sh2'}", f"-I{dsp / 'Include'}",
           f"-I{dsp / 'PrivateInclude'}", f"-I{UPSTREAM / 'Drivers/CMSIS/Include'}",
           str(HOST / "ins_replay.c"), *(str(dsp / "Source" / f) for f in DSP), "-lm", "-o", str(out)]
    if variant == "gyro":
        if model_dir is None:
            raise SystemExit("the gyro variant needs --model-dir")
        cmd[4:4] = ["-DEKF_GYRO_MODEL", f"-I{Path(model_dir).resolve()}"]
    cmd[4:4] = [f"-D{d}" for d in defines]
    subprocess.run(cmd, check=True)
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("variant", choices=PATCHES)
    parser.add_argument("out", type=Path)
    parser.add_argument("--model-dir", type=Path)
    parser.add_argument("-D", dest="defines", action="append", default=[], metavar="NAME=VALUE")
    args = parser.parse_args()
    print(build(args.variant, args.out, args.model_dir, args.defines))
