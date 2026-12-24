# 다리 신경망 (3 -> 16 -> 12)

입력은 속도와 걸음 박자(sin, cos), 출력은 로봇 다리 관절 12개의 각도(도)입니다.

- 보기: `./run.sh -- --legnet` (Windows PowerShell 은 `.\run.bat -- --legnet`)
- 조작: WASD/화살표 이동, Shift 달리기, `[` `]` 걷는 속도, 1·2·3 신경망, T 제자리, F 느리게, Space 멈춤

다시 학습하기 (`base_anim.txt` 는 game2 브랜치의 `Data/Object/game2/chars/base_parts/base_anim.txt`)

```
python3 make_leg_table.py base_anim.txt ../../Data/Object/legnet/truth.csv
g++ -std=c++11 -O2 train.cpp -o /tmp/train
/tmp/train ../../Data/Object/legnet/truth.csv /tmp 16 1 full     # 칸 16, 시드 1
cp /tmp/weights_full.txt ../../Data/Object/legnet/net1.txt
for t in 0 10 30 100 300 1000 5000; do cp /tmp/weights_full_$t.txt ../../Data/Object/legnet/learn/net1_$t.txt; done   # 배우는 과정
python3 make_legs_urdf.py ../../Data/Object/legnet               # 로봇과 바닥 모델
```
