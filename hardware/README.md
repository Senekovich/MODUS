# ハードウェア

左右の車輪をそれぞれモーターで駆動し、車体の前方をキャスターで支えます。寸法と質量は[機体の仕様](../docs/cansat-overview.md#機体の仕様)、使用部品は[機体の部品表](../bom/cansat.csv)にまとめています。

| 機体モデル | 骨格 |
|---|---|
| ![機体の3Dモデル](images/rover-render.png) | ![スケルトン表示](images/rover-skeleton.png) |

## 構造

着地の衝撃を和らげるため、タイヤのスポークを螺旋状にしました。タイヤが軸から抜けにくいように、軸とタイヤを一体で造形しています。Blender では外周に72個の歯を等間隔に配置しました。

車体は FRP 板と 3D プリントした部品を組み合わせ、モーターカバーも 3D プリンターで作りました。基板は機能ごとに2枚に分ける設計です。

| タイヤのモデル | 印刷したタイヤ | モーターカバー |
|---|---|---|
| ![タイヤのモデル](images/tire-cad.png) | ![印刷したタイヤ](images/tire-printed.jpg) | ![モーターカバー](images/motor-cover-printed.jpg) |

## 試作タイヤ

スポークの形を比較するため、直径 50 mm、幅 15 mm のタイヤを3種類設計しました。下の図は左から[曲線スポーク](cad/tire-50mm-curved-spoke.stl)、[ハニカム](cad/tire-50mm-honeycomb.stl)、[螺旋](cad/tire-50mm-spiral.stl)です。各リンクから STL を取得できます。いずれも mm 単位で作成した閉じた形状です。

![試作タイヤ3種](images/tire-prototypes.png)

実機用タイヤの高さは 140 mm です。小型の試作品のうち、曲線スポークとハニカムの2種類を TPU で造形し、比較試験を進めています。

## 基板

Raspberry Pi に接続する 94 × 49.5 mm の基板を KiCad 10 で設計しています。[ピン割当](pcb/pinmap.csv)と[基板の部品表](../bom/mainboard.csv)は、[KiCad の基板ファイル](pcb/cansat-mainboard.kicad_pcb)から書き出しました。

![部品配置](pcb/layout.png)

**現在のファイルは部品配置の検討用です。** 製造に進むには、回路図（`.kicad_sch`）の作成、配線、GND ベタの設定が必要です。基板の外形線は銅箔層の `F.Cu` に描かれているため、外形として認識させるには `Edge.Cuts` に移します。

昇圧コンバータ（U1）は未購入です。モータードライバ L293D の定格は連続 0.6 A、ピーク 1.2 A です。電圧降下も大きいため、JGA25-370 の始動電流と拘束電流を測定し、[データシート](https://www.ti.com/lit/ds/symlink/l293d.pdf)と照らし合わせて選定を見直します。

## 電装のブロック図

制御回路（1S）とモーター（2S）には別々の電池を使い、GND は1か所で接続します。図を編集できるように、元の PNG を Mermaid 形式（`.mmd`）に書き起こしました。

| 図 | 編集用 | 元の画像 |
|---|---|---|
| 全体 | [system.mmd](electronics/system.mmd) | [system.png](electronics/system.png) |
| 1S系 | [power-1s.mmd](electronics/power-1s.mmd) | [power-1s.png](electronics/power-1s.png) |
| 2S系 | [power-2s.mmd](electronics/power-2s.mmd) | [power-2s.png](electronics/power-2s.png) |
| GND | [ground.mmd](electronics/ground.mmd) | [ground.png](electronics/ground.png) |

ブロック図は設計初期のものです。配線や部品の選定には、表の右欄に示した現在の基板データを参照してください。

| 項目 | 初期のブロック図・発表資料 | 現在の基板データ |
|---|---|---|
| モータードライバ | TB6612FNG ×1 | L293DNE ×2 |
| LoRa の接続 | USB シリアル（[通信プログラム](../software/telemetry.py)もこの方式） | SPI |
| 3.3V の供給 | マイコンから | 専用レギュレータ(U2) |
| ヒューズ | 記載なし | 1S系・2S系に各1 |

## 公開している設計データ

公開している CAD データは、試作タイヤ3種の STL です。実機用タイヤ、モーターカバー、車体の CAD と編集用ファイル（`.blend`、STEP）、印刷条件、回路図、組立手順は含んでいません。
