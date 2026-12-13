# game2 맵 (첫 판)

PvP 파밍 게임(가칭) 의 맵. 기획서 4부 맵 v4(9구역) 를 그대로 3D 로 옮긴 간결한 첫 판이다.

```bash
node tools/make_game2_map.js                       # Data/Object/game2/ 아래에 다시 만든다
./build/bin/simul_main Data/Object/game2/game2_map.glb   # 3D 뷰어로 보기
```

| 파일 | 내용 |
|---|---|
| `Data/Object/game2/game2_map.glb` | 지도 모델 (노드: Terrain, Water, Castle, Bridges, Trees, Houses, Landmarks, Starts) |
| `Data/Object/game2/ground.txt` | 땅 높이 표 (5 m 칸). 0 보다 낮은 곳은 물(해자, 강, 늪 웅덩이) |
| `Data/Object/game2/obstacles.txt` | 나무·집·바위·탑 같은 원 장애물 (x y 반지름) |
| `Data/Object/game2/zones.txt` | 9구역 이름·가운데, 출발 지점 4곳 |

- 크기 900 × 900 m, 가운데(성터)가 원점, 엔진 좌표(Z-up, m). 구역 하나 약 300 m, 경계는 구불구불하고 높이는 부드럽게 이어진다.
- 구역: 모서리 = 출발 + 파밍(사냥꾼 숲, 강변 어촌, 수도원 평원, 설원 마을), 위·아래 가운데 = 강한 보스(불의 화산, 모래 협곡), 좌·우 가운데 = 쉬운 보스 + 잡몹(안개 늪, 버려진 광산), 한가운데 = 잿빛 성터(해자 + 다리 4곳).
- 아직 없는 것: 구역 기믹(용암 분출, 모래폭풍, 안개, 발자국, 갱도), 상자·보스·잡몹 배치, 서버 연결. 이름은 모두 임시.

![전체](map3d_overview.png)
![성터](map3d_castle.png)

## 캐릭터

```bash
node tools/make_game2_characters.js     # Data/Object/game2/chars/ 아래에 다시 만든다
```

| 파일 | 내용 |
|---|---|
| `Data/Object/game2/chars/spearman.glb` | 창병 (중거리). 사슬 갑옷과 푸른 겉옷, 챙 있는 둥근 쇠 투구, 작은 원형 방패, 약 2.6 m 창을 두 손으로 겨눈 자세. 정적 모델 |
| `Data/Object/game2/chars/archer.glb` | 궁수 (원거리). 오른손에 연발 석궁(평타, 가까운 거리), 등에 특대궁(약 2.4 m, 먼 거리)과 화살통. 가죽 조끼, 초록 망토, 깃털 단 둥근 모자. 정적 모델 |
| `Data/Object/game2/chars/assassin.glb` | 암살자 (근접). 검은 두건·망토, 붉은 목도리, 단검 두 자루, 등 뒤 투척 단검 셋. 키 약 1.75 m, 발이 원점, 앞이 +Y. 정적 모델 (걷기 동작은 다음 단계) |

![암살자](char_assassin.png)
![창병](char_spearman.png)
![궁수](char_archer.png)

## 캐릭터 동작 (마디 인형)

`node tools/make_game2_rigs.js` 로 세 캐릭터를 14 마디(궁수는 특대궁까지 15 마디)로 나누고 동작 9종을 붙인다.

| 동작 | 이름 | 비고 |
|---|---|---|
| 서기 / 걷기 / 뛰기 | Idle / Walk / Run | 반복 재생 |
| 공격 (평타) | Attack (암살자는 Attack1·2) | 암살자 단검 하나 2연타 (1타 안쪽→바깥쪽 베기, 2타 바깥쪽→안쪽 베기), 몸은 대각선, 왼손은 엉덩이 뒤, 창병 찌르기, 궁수 연발 석궁 3연사 |
| 회피 | Dodge | 몸을 낮추며 옆으로 비킴 |
| 대시 공격 | DashAttack | 낮게 뛰어들며 공격 (암살자는 두 걸음 달려 들어가(약 1.8 m, 이 동작만 앞으로 가는 거리를 담음) 크게 내디디며 1타 베기, 궁수는 미끄러지며 석궁) |
| 구르기 | Roll | 몸을 말고 앞으로 한 바퀴 |
| 구르기 공격 | RollAttack | 구른 뒤 일어나며 대시 공격 자세 |
| 강공격 | HeavyAttack | 암살자 회전 베기, 창병 밀쳐내기(오른쪽에서 왼쪽으로 쓸기), 궁수 특대궁 (등에서 꺼내 당겨 쏘고 다시 멤) |

출력 (`Data/Object/game2/chars/`):
- `<이름>_rig.glb`: 마디 계층 + glTF 동작 9개. three.js `AnimationMixer` 로 바로 재생.
- `<이름>_parts/pN.glb` + `<이름>_anim.txt`: 엔진(Qt)용. 형식은 군인 마디 인형 `human_anim.txt` 와 같음 (마디 순서 hips head LArm LFore LHand RArm RFore RHand LUpLeg LLeg LFoot RUpLeg RLeg RFoot). 단 앞쪽이 GLB -Z.
- 몸의 실제 이동(앞으로 나아가기, 구르며 이동)은 게임이 맡고, 동작은 제자리 몸짓만 담는다.

![암살자 동작](anim_assassin.png)
![창병 동작 1](anim_spearman_1.png)
![창병 동작 2](anim_spearman_2.png)
![궁수 동작](anim_archer.png)

### 동작 곡선 편집

- `make_game2_rigs.js` 가 `chars/anim_keys.json` (캐릭터별 동작의 키와 자세 전부)을 같이 낸다. 편집 페이지가 이것을 읽는다.
- 편집 페이지에서 고친 내용(JSON)을 `chars/anim_edits.json` 으로 저장하고 `node tools/make_game2_rigs.js` 를 다시 돌리면, 그 동작만 고친 값으로 바뀐 glb/엔진 파일이 나온다.
  형식: `{ "캐릭터": { "동작": { "len": 초, "interp": "ease|spline|linear", "keys": [[시각, 자세], ...] } } }`
- 보간: ease (키마다 부드럽게 멈춤, 기본), spline (키를 지나는 Catmull-Rom 곡선), linear (직선).
