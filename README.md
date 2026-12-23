# MODUS

[English](README.en.md)

私たち **TachikawaGlazers** は、第23回種子島ロケットコンテストの「自律制御カムバック」に取り組む高校生チームです。目標は、パラシュートで着地した CanSat が自分の位置と向きを割り出し、赤いコーンまで自力で走ることです。

![CanSat の車体と左右の螺旋タイヤを示す3Dモデル](hardware/images/rover-render.png)

機体は収納時の直径が 142 mm で、左右のタイヤには着地の衝撃を和らげるために螺旋状のスポークを採用しました。走行中は GPS と9軸センサで進み、ゴール付近ではカメラでコーンを捉える設計です。

この機体をもとに、探査する場所や目的に合わせてセンサや足回りを交換できるローバーを構想しています。名前は **MODUS**（Modular Open-source Deployable Utility System）です。

## 設計とプログラム

[機体の技術概要](docs/cansat-overview.md)では、着地からゴールまでの制御の流れや、パラシュートの直径を 800 mm から 1,300 mm に変更した理由を紹介しています。

| 資料 | 内容 |
|---|---|
| [大会資料](docs/README.md) | 大会に提出した設計計画書と、その後の設計変更 |
| [ハードウェア](hardware/README.md) | 車体の構造、試作タイヤの STL、基板の部品配置と配線の構想 |
| 部品表 | [機体](bom/cansat.csv)・[基板](bom/mainboard.csv) |
| [ソフトウェア](software/README.md) | Raspberry Pi で動かす Python プログラムの設定、起動方法、テスト |
| [シミュレーション](simulation/README.md) | 降下速度と走行軌跡を計算する Simulink モデル |

実機を扱う前に[安全上の注意](SAFETY.md)をお読みください。修正や試験結果の共有については[参加方法](CONTRIBUTING.md)をご覧ください。

## ライセンス

ハードウェアには CERN-OHL-S-2.0、コードには MIT、文書とデータには CC BY 4.0 を適用しています。詳しくは[適用範囲](LICENSE.md)と[第三者の権利・出典](NOTICE.md)をご覧ください。
