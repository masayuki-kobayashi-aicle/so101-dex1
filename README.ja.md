[English](README.md) | [日本語](README.ja.md)

# so101-dex1

[![CI](https://github.com/masayuki-kobayashi-aicle/so101-dex1/actions/workflows/ci.yml/badge.svg)](https://github.com/masayuki-kobayashi-aicle/so101-dex1/actions/workflows/ci.yml)

**SO101 リーダーアーム**（6 軸、モーター ID 1〜6）で **SO101 フォロワーアーム**（アーム 5 軸、モーター ID 1〜5）と
**Unitree Dex1-1 グリッパー**（[`dex1-console`](https://github.com/masayuki-kobayashi-aicle/dex1-console) 経由、
ESP-Prog FT2232H + MAX3485、6 Mbaud RS-485）をリアルタイム遠隔操作するためのスタンドアロンパッケージです。

## 安全上の注意と免責事項

> **Unitree Robotics とは無関係の非公式プロジェクトです。** Unitree 公式の拡張ボックスを使わずに RS-485 で
> Dex1-1 ハンドを直接制御する非公式な方法であり、メーカー保証の対象外となる場合があります。すべて自己責任で
> ご使用ください。

実機への通電や動作の前に、以下を必ず確認してください。

- **Dex1-1 ハンドの 24 V 電源:** Unitree Dex1-1 は高出力の 24 V アクチュエーターです。指の可動範囲に手や物を
  近づけず、すぐ電源を切れる状態で目視しながら操作してください。初回動作の前に `dex1-console` の
  [配線ガイド (`docs/wiring.md`)](https://github.com/masayuki-kobayashi-aicle/dex1-console/blob/main/docs/wiring.md)
  と [安全ガイド (`docs/safety.md`)](https://github.com/masayuki-kobayashi-aicle/dex1-console/blob/main/docs/safety.md)
  を必ずお読みください。
- **5 V リーダー用と 12 V フォロワー用の AC アダプターの誤接続に注意:** SO101 リーダーアームは通常 **5 V** の
  Feetech STS3215 サーボ、フォロワーアームは **12 V** のサーボを使用します。**5 V と 12 V のアダプターを絶対に
  取り違えないでください。** 5 V のリーダーに 12 V を供給するとサーボが破損する恐れがあり、12 V のフォロワーに
  5 V を供給すると電圧不足で不安定な動作になります。
- **非常停止:** `Ctrl-C`（または `SIGTERM`）でテレオペループを直ちに終了し、フォロワーのトルクを切ったうえで
  Dex1-1 ハンドに `BRAKE` を送信します。Dex1-1 側で異常（`MError`、過熱、追従誤差、3 回連続の無応答）を検出した
  場合も自動で停止してブレーキをかけます。

## 主な特徴

- **デフォルトで 5 軸フォロワーバス構成:** Feetech モーター ID 6（`gripper`）をバス構成から除外しているため、
  純正グリッパーを Dex1-1 に交換してもバスエラーが起きません。既存の 6 軸用キャリブレーションファイルも自動で
  フィルタリングします（ID 6 が配線されたままの場合は `--follower-has-gripper` を指定してください。指定しても
  ID 6 には指令を送りません）。
- **macOS の CH340/CH343 半二重通信に対応:** `sync_read` / `sync_write` を使わず、シリアル入力バッファを
  リセットしながら 1 軸ずつ個別に `read` / `write` を行います。
- **5 V SO101 リーダーの通信エラー耐性:** リーダーの各モーター読み取りを最大 3 回リトライ（`2 ms` 待機）し、
  一時的な読み取り失敗は直前の有効な姿勢を保持したまま最大 5 ティック連続まで耐えたうえで、上限到達時に安全停止
  します。
- **Dex1-1 の安全機能:** 実機モードでは `dex1-rs485` の対話型プリフライトを最初に実行し、グリッパー指令を
  1 ティックあたり `limits.max_speed_rad_s / rate_hz` に速度制限します。全返信を監視（`MError`、温度、追従誤差、
  無応答）し、JSONL ログを記録し、終了・`Ctrl-C`・`SIGTERM`・異常時に必ずブレーキをかけます。
- **`lerobot` の遅延インポート:** `list-ports`、`probe`、モック実行、単体テストは `lerobot` 未インストールでも
  動作します。
- **日英バイリンガル対応:** `--lang en|ja` で操作メッセージとプリフライトの案内を英語／日本語に切り替えられます。

## クイックスタート

### 1. クローンとインストール

Python 3.11 以上が必要です。

```sh
git clone https://github.com/masayuki-kobayashi-aicle/so101-dex1.git
cd so101-dex1
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[teleop,dev]"
```

**すでに `lerobot` の仮想環境がある場合:** `lerobot` の仮想環境を有効化したうえで、`lerobot` 側の依存関係を
上書きせずに `dex1-rs485` と `so101-dex1` をインストールできます。

```sh
pip install "dex1-rs485[espprog] @ git+https://github.com/masayuki-kobayashi-aicle/dex1-console.git"
pip install --no-deps -e .
```

**OS ごとの補足:**
- **macOS:** ESP-Prog（FT2232H）用に `libusb` が必要です（`brew install libusb`）。macOS の CH340/CH343
  半二重シリアルは、個別 `read`/`write` とバッファリセットにより自動で安全に処理されるため、`lerobot` 側への
  パッチは不要です。
- **Linux:** FTDI ESP-Prog（`0403:6010`）および CH340/CH343 シリアルデバイス（`/dev/ttyACM*` / `/dev/ttyUSB*`）
  への USB アクセス権限（udev ルールなど）を設定してください。

### 2. ハードウェアなしでの動作確認

**実機を一切つながずに** 以下の 3 つのコマンドを実行し、インストールと動作を確認してください。

```sh
pytest
```

期待される出力（終了コード `0`）:

```text
38 passed in 2.5s
```

```sh
so101-dex1 list-ports
```

期待される出力（終了コード `0`。接続機器によって一覧は変わります）:

```text
Serial ports:
  (none)
ESP-Prog / FTDI USB devices:
  (none)
```

```sh
so101-dex1 teleop --transport mock --mock-arm --duration 2
```

期待される出力（終了コード `0`）:

```text
log: ~/.local/share/dex1-rs485/logs/teleop-YYYYMMDD-HHMMSS.jsonl
teleop running (25 Hz, strength 100%, arm=MockSOFollower; Ctrl-C to stop)
  tick=25  leader_grip= 99.6  cmd=1.493 rad  q=1.353 rad  temp=30/30 C  24.0 V
  tick=50  leader_grip=  0.4  cmd=1.673 rad  q=1.807 rad  temp=30/30 C  24.0 V
teleop stopped after 50 ticks (braked)
```

### 3. 実機でのステップ・バイ・ステップ手順

#### ハードウェア構成の目安

| デバイス | ポート / ID の例 | 備考 |
| --- | --- | --- |
| SO101 リーダー（5 V） | `/dev/cu.usbmodemLEADER`（Linux: `/dev/ttyACM0`） | CH340/CH343 USB シリアル。**6 サーボ（ID 1〜6）**: アーム 5 軸＋グリッパートリガー |
| SO101 フォロワー（12 V） | `/dev/cu.usbmodemFOLLOWER`（Linux: `/dev/ttyACM1`） | CH340/CH343 USB シリアル。**5 サーボ（ID 1〜5）**: アーム 5 軸のみ |
| Unitree Dex1-1（24 V） | モーター ID `7`（右手のデフォルト） | ESP-Prog（FT2232H、`0403:6010`）＋ MAX3485（6 Mbaud） |

#### ステップ 3.1: リーダーとフォロワーのポートを特定する

まず読み取り専用の `list-ports` を実行します（デバイスを開いたり動かしたりしません）。

```sh
so101-dex1 list-ports
```

SO101 の USB コントローラーは `[SO101 / CH340/CH343 USB-Serial]`、ESP-Prog は `0403:6010 [ESP-Prog FT2232H]`
として表示されます。

**リーダー（6 サーボ、ID 1〜6）** と **フォロワー（5 サーボ、ID 1〜5）** のポートを見分けるには、以下の手順が
確実です。
1. 両方の SO101 の USB ケーブルを抜いた状態で `so101-dex1 list-ports` を実行します。
2. **リーダー側のみ**（6 サーボ、ID 1〜6、5 V 電源）を接続して `so101-dex1 list-ports` を実行し、増えたポートを
   `--leader-port`（下記の例では `/dev/cu.usbmodemLEADER`）としてメモします。
3. 続けて **フォロワー側**（5 サーボ、ID 1〜5、12 V 電源）を接続して `so101-dex1 list-ports` を実行し、増えた
   ポートを `--follower-port`（下記の例では `/dev/cu.usbmodemFOLLOWER`）としてメモします。

#### ステップ 3.2: Dex1-1 ハンドの疎通確認（読み取り専用）

グリッパーを動かさずに RS-485 通信だけを確認します。

```sh
so101-dex1 probe --id 7
```

期待される出力（終了コード `0`）:

```text
id=7 OK  q=0.002 rad  temp 30/30 C  24.0 V  MError 0x0  crc A
```

応答がない場合は、24 V 電源と MAX3485 の配線を
[`dex1-console/docs/wiring.md`](https://github.com/masayuki-kobayashi-aicle/dex1-console/blob/main/docs/wiring.md)
で確認してください。

#### ステップ 3.3: テレオペ開始前にキャリブレーションの基準姿勢を確認する

> **キャリブレーション基準位置の注意:** テレオペを始める前に、SO101 リーダー（`--leader-id`、デフォルト
> `so101_leader`）とフォロワー（`--follower-id`、デフォルト `so101`）のキャリブレーションで **物理的な 0 度
> （基準姿勢）が一致していること**、および角度モード（デフォルトは `--use-degrees`）が揃っていることを必ず
> 確認してください。基準姿勢がずれていると、開始直後にフォロワーが想定外の角度へ急激に動こうとします。
>
> 開始時はリーダーとフォロワーを近い姿勢に置き、初回は必ず `--max-relative-target 10` を付けて 1 ティック
> あたりのフォロワー移動量を 10 度以下に制限してください。

#### ステップ 3.4: リアルタイム遠隔操作を開始する

```sh
so101-dex1 teleop \
  --transport espprog \
  --id 7 \
  --leader-port /dev/cu.usbmodemLEADER \
  --follower-port /dev/cu.usbmodemFOLLOWER \
  --max-relative-target 10 \
  --rate-hz 25 \
  --strength 100
```

`--transport espprog` では、最初に `dex1-rs485` の対話型プリフライト（接続確認・状態確認・閉じた指の目視確認・
小さなテスト動作）が実行され、合格したあとに SO101 アームへ接続して 25 Hz の制御ループを開始します。停止したい
ときはいつでも `Ctrl-C` を押してください（自動でブレーキがかかります）。

## 主なオプション

- `--max-relative-target 10`: フォロワー各関節の 1 ティックあたりの最大移動量を制限します（デフォルトの
  `--use-degrees` 時は度単位）。初回実行やキャリブレーション確認時に推奨されます。
- `--no-calibrate`: すでにキャリブレーション済みの場合、接続時のキャリブレーション確認プロンプトを省略します。
- `--invert-gripper`: リーダーのグリッパー開閉方向を反転して Dex1-1 に割り当てます。
- `--leader-gripper-min 0 --leader-gripper-max 100`: リーダーの `gripper.pos` の入力範囲（Dex1-1 の全閉〜全開
  に対応）を調整します。
- `--no-arm`: フォロワーアームを接続・制御せず、Dex1-1 グリッパーのみを操作します（`--leader-port` を指定すれば
  実機のリーダートリガー入力を使い、省略すればシミュレート入力を使います）。
- `--follower-has-gripper`: フォロワー側に純正グリッパー（モーター ID 6）が配線されたままの場合に指定します
  （バス認識には含まれますが、指令は送りません）。
- `--lang ja`（または環境変数 `SO101_DEX1_LANG=ja` / `DEX1_LANG=ja`）: 操作メッセージとプリフライトの案内を
  英語／日本語に切り替えます（デフォルト `auto` はロケールに従います）。`--help` と JSONL ログは常に英語のまま
  です。
- `--no-log` / `--log-dir PATH`: JSONL テレメトリログの無効化または保存先変更（デフォルト:
  `~/.local/share/dex1-rs485/logs`）。

## AI エージェント向け情報

ハードウェアなしの検証手順と期待出力、安全ルール、リポジトリ規約については [AGENTS.md](AGENTS.md) を参照して
ください。

## コントリビューションとセキュリティ

- コントリビューションの際は [CONTRIBUTING.md](CONTRIBUTING.md)（安全ルールおよび実機／モックテストの明記）を
  ご確認ください。
- 脆弱性や安全上のバグは公開 Issue ではなく [SECURITY.md](SECURITY.md) の手順で非公開に報告してください。

## ライセンス

Apache-2.0（[LICENSE](LICENSE)）。
