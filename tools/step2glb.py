#!/usr/bin/env python3
"""STEP(.step/.stp) 를 GLB 로 변환한다. (오류 메시지는 Windows 콘솔 코드페이지에서 깨지지 않도록 ASCII 로 쓴다.)
 뷰어(simul_main)가 STEP 을 열 때 내부에서 호출한다.

사용법:
    python3 tools/step2glb.py 입력.step 출력.glb [--tol 0.01]

필요한 것 (무료, 한 번만 설치):
    pip install cascadio

- cascadio 는 OpenCASCADE(LGPL 2.1 + 예외)로 STEP 을 삼각형 메시로 바꾼다.
  이 스크립트를 따로 실행하는 방식이라 simul 의 빌드에는 OpenCASCADE 가 들어가지 않는다.
- 결과는 미터 단위(glTF 규약)이다. 곡면은 삼각형으로 근사되므로 --tol 이 작을수록 매끈하고 파일이 커진다.
- 종료 코드: 0 성공, 2 인자 오류, 3 cascadio 없음, 4 변환 실패.
"""
import os
import sys


def main(argv):
    args = [a for a in argv[1:] if not a.startswith("--")]
    tol = 0.01
    if "--tol" in argv:
        i = argv.index("--tol")
        try:
            tol = float(argv[i + 1])
            args = [a for a in args if a != argv[i + 1]]
        except (IndexError, ValueError):
            sys.stderr.write("--tol needs a number\n")
            return 2
    if len(args) != 2:
        sys.stderr.write("usage: step2glb.py in.step out.glb [--tol 0.01]\n")
        return 2
    src, dst = args
    if not os.path.isfile(src):
        sys.stderr.write("input file not found: %s\n" % src)
        return 2
    try:
        import cascadio
    except ImportError:
        sys.stderr.write("cascadio is not installed for this python (%s). Install: \"%s\" -m pip install cascadio\n" % (sys.executable, sys.executable))
        return 3
    try:
        rc = cascadio.step_to_glb(src, dst, tol_linear=tol, tol_angular=0.5, tol_relative=False,
                                  merge_primitives=True, use_parallel=True)
    except Exception as e:  # cascadio 는 C++ 예외를 파이썬 예외로 올린다
        sys.stderr.write("conversion failed: %s\n" % e)
        return 4
    if rc != 0 or not os.path.isfile(dst) or os.path.getsize(dst) == 0:
        sys.stderr.write("conversion failed (code %s): %s\n" % (rc, src))
        return 4
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
