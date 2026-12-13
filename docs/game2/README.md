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
