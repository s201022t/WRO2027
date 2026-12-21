# セッション引継ぎ

2026-12-21 更新。作業場所はこのチェックアウトのルート。次回は [AGENTS.md](AGENTS.md)、[統合指示書](WRO2027_MASTER_DEVELOPMENT.txt) 全文、[レビュー台帳](REVIEW_STATUS.md)、実測結果を確認し、下記の Git 差分を保護する。

## 再開点

- 現在は main。基点 326c83e。最新 HEAD は git log -1 で確認。起動・停止時の校正で新規ジャイロ読取完了間隔と ADC 取得後の鮮度、全体期限、非常停止を検査。次は駆動電源を切った Passive で起動・再校正時間、動揺時の再取得、終端での GP21 とタイムアウト時の FAULT、校正版が変化しないことを確認。実機未検証。
- 前回は main。基点 43d021c。最新 HEAD は git log -1 で確認。READY 時の GP20 を StartLatch で監視。入力観測の中断後は再解放を要求。走行中の停止は従来の PressLatch、GP21 は独立。次は駆動電源を切り Passive で校正直後・通信負荷時・押しっぱなし・再押下を確認し、読取間隔と応答時間を測る。10 ms の上限は暫定、実機未検証。
- 前回は main。基点 e364241。最新 HEAD は git log -1 で確認。App.routes の stops に制動・整定・保持中の左右輪速度と変位の集計を追加。次は実測した符号付き mm/count と同じ記録周期で各位相の変位を外部測定と照合する。実測ログなし、実機未検証。
- 前回は main。基点 6a2dff8、最新 HEAD は git log -1 で確認。App.routes の区間別 yaw 集計を追加。既存の V2 原本にも利用可。次は同じ記録周期の左右30/45/90/180度のログで角速度ピーク、反転、角加速度、区間時間を比較し、外部計時・角度と照合する。実測ログなし、実機未検証。
- 前回は main。基点 c2119bc の [CI](https://github.com/s201022t/WRO2027/actions/runs/50807862871) は全4ジョブ成功。最新 HEAD は git log -1 で確認。App.routes --outcomes で競技成否・成功走の時間・成功率下限を集計。次は実機で成功条件と走数を事前固定し、全走の成否と外部計時を原本に照合する。実測ログなし、実機未検証。
- 前回は main。基点 7afe407（[PR #10](https://github.com/s201022t/WRO2027/pull/10) マージ済み）。最新 HEAD は git log -1 で確認。ユーザー指定でブランチ分割を省略。AutoFF 独立評価に学習範囲内外の誤差を追加。次は別日・別負荷で収集した8走から左右・正逆別の範囲外件数と誤差を確認。実測ログなし、実機未検証。
- 前回は codex/benchmark-core-mode。基点は 8a5df31（[PR #9](https://github.com/s201022t/WRO2027/pull/9) マージ済み）。最新 HEAD は git log -1 で確認。単・双比較で firmware.bin 内の構成と共通ソース ID を確認する。次は同じツールチェーン・依存版で再ビルドした両構成で各120秒の Passive 計測を行う。旧版は比較対象外。実機未検証。
- 前回は codex/recovery-parity。基点は faa6e00（[PR #8](https://github.com/s201022t/WRO2027/pull/8) マージ済み）。最新 HEAD は git log -1 で確認。ACK と評価の前に試行と保存ログ、存在する V2 復旧コピーを照合する。通常再開と再ダウンロード、復旧中断や破損、ACK 応答消失を通信モックで試験。次は実 BLE で同一走行の3ファイルと機体側の受領 ID を確認する。実機未検証。
- 前回は codex/archive-recovery。基点は d9e9e54（[PR #7](https://github.com/s201022t/WRO2027/pull/7) マージ済み）。最新 HEAD は git log -1 で確認。App.session recover は完全受信済みの V2 ログをオフラインで別フォルダへ復旧する。機体 ACK と試験進捗は変更しない。実機での電源断は未検証。次は通常の再受信と復旧コピーで同一の原本・メタデータが得られるか実機で照合する。
- 前回は codex/timing-coverage。基点は 9a66223（[PR #6](https://github.com/s201022t/WRO2027/pull/6) マージ済み）。最新 HEAD は git log -1 で確認。App.routes の by_end で終端観測別の比較と欠測率の確認が可能。最終行だけ動作中の原本は所要時間の評価を拒否する。次は実機で外部計時を記録し、両群の標本数・差・外れ値を照合する。実測未検証。
- 前回は codex/route-evidence。基点は 2c5cece（PR #5 のマージ）。最新コミットは git log -1 で確認する。App.routes に外部計時の任意照合と試行順・校正版・profile の照合を追加した。利用方法は README の「外部計時との照合」を参照。次は実機で同じ区間を外部計時し、end_observed 別に差と欠測件数を確認する。実測未検証。
- 前回のブランチは codex/route-analysis。基点は 53c480c。[PR #4](https://github.com/s201022t/WRO2027/pull/4) は 2026-12-21 にマージ済み。[PR #5](https://github.com/s201022t/WRO2027/pull/5) の初回コミットは e91428e。続く変更で App.routes と Tests/test_routes.py を追加。最新の HEAD は git log -1 で確認。区間別の時間・動作間の待ちと観測限界を新規解析に追加。既存の解析キャッシュは変更しない。同一コースの複数走行で区間ごとのばらつきと失敗率を比較できる。次は実測の終端と記録の差を外部計時で照合する。実ログなし。
- 前回のブランチは codex/ota-recovery。基点は fd036bd（PR #3 のマージ）。PR #3 は2026-12-21にマージ済みで、最終 f40a6b4 の CI は全4ジョブ成功。[PR #4](https://github.com/s201022t/WRO2027/pull/4) の初回コミットは 56d8f96。続く修正で wire.py の END 再送を禁止し、保存エラーを各段階で模擬した。最新の HEAD は git log -1 で確認。通信切断と起動変更を区別し、更新終了後は新しい起動 ID を要求する。実 OTA は未検証。次は実機の保存容量不足と USB 復旧を確認する。模擬試験は PC がエラー応答時に書き込みを止める範囲。
- 以前のブランチは codex/offline-validation。開始時 HEAD は 767f777（origin/main）。16a07eb と 4d724dc は [PR #2](https://github.com/s201022t/WRO2027/pull/2) でマージ済み。Linux の Qt 依存不足を修正後、同 PR の CI は全件合格。
- 続きで records と logs の原本・CSV・ヘッダー照合、session の保存前監査と restore、App.benchmark、App.learning.holdout を追加。旧 checkpoint では試験を再開しない。使い方は README 参照。e14a30c を [PR #3](https://github.com/s201022t/WRO2027/pull/3) にプッシュ。続けて AutoFF の全行で出力・極性を検査し、微分窓の端も含めて振幅を比較するよう修正。次は実測ログで励振の連続性と正逆の出力範囲を確認する。
- 元の基点は 6c5e183。統合指示書の当初の全272行と収録4原本を照合して AGENTS、台帳、引継ぎを先に作成。最初の実装は codex/integrated-development の 7850315 に含まれ、上記マージに反映済み。初回分も調査する場合は `git diff 6c5e183 HEAD` を参照。旧資料の実装状況はその時点の記録として保持した。
- 追加分は起動時の基板・設定検査、停止確認、LED、白黒校正、設定世代切替、実ビルド修正、PC の走行別解析・採用報告再照合、比較中の許容値違反による即時復元、履歴再開、テスト、運用手順。受入残件は台帳の各行を参照。
- 実機記録、実測ゲイン、採用済みモデルなし。自動テストはホスト C++、合成ログ、通信モック。実機試験、書込、実鍵の生成・登録、実 BLE、OTA、競技運用、別 PC と追加分のリモート CI は未検証。**Passive、enable=false、powerVerified=false、servoPowerVerified=false、mmL/mmR=0 を維持。**

## 再現コマンド

既設の .venv は Python 3.12.14、PlatformIO 6.2.0。初回環境構築は [README](README.md) を参照。Windows で py が使えない場合は Python 3.12 の実行ファイルを直接指定する。生成物、キャッシュ、鍵、原本は Git に追加しない。

```powershell
git status -sb
git log -5 --oneline
git diff
git diff --cached
git ls-files --others --exclude-standard
. ./Tools/env.ps1
$env:OPENBLAS_NUM_THREADS='1'
$env:QT_QPA_PLATFORM='offscreen'
python -m pytest -q --tb=short Tests
pio run -d Robot -e motion2350 -j 2
pio run -d Robot -e single -j 2
pio run -d Bridge -e xiao -j 2
python -m App.session --help
git diff --check
```

今回の失敗なし。python -m pytest -q Tests/test_firmware.py が2件、OPENBLAS_NUM_THREADS=1 で python -m pytest -q Tests --ignore=Tests/test_firmware.py が177件合格。Robot 両構成と Bridge は -j 1 で成功（.cache/calguard-robot.log、.cache/calguard-bridge.log、.cache/calguard-tests.log）。

ba5be17 の Linux CI で Tests/runtime.cpp の initializer_list ヘッダー不足を検出し明示追加。前回は python -m pytest -q Tests/test_firmware.py が2件合格。ビルドと並行した Python 試験が40件分の進捗後に終了（原因不明）。ビルド後に OPENBLAS_NUM_THREADS=1 で python -m pytest -q Tests --ignore=Tests/test_firmware.py を再実行し177件合格。3構成とも -j 1 で成功（.cache/button-robot.log、.cache/button-bridge.log、.cache/button-retry.log）。前回は python -m pytest -q Tests --ignore=Tests/test_firmware.py で177件合格。並行実行時に Zig Unexpected で失敗した2件は python -m pytest -q Tests/test_firmware.py で単独再実行し合格。3構成とも -j 1 で成功（.cache/stop-robot.log、.cache/stop-bridge.log）。前回は python -m pytest -q Tests で170件合格。Zig Unexpected の2件は python -m pytest -q Tests/test_firmware.py で単独合格。Robot 2構成と Bridge は -j 1 で成功（.cache/yaw-robot.log、.cache/yaw-bridge.log）。前回は python -m pytest -q Tests で165件合格、Zig Unexpected の2件は制限環境外で python -m pytest -q Tests/test_firmware.py により合格。3構成ビルド成功（.cache/outcome-robot.log、.cache/outcome-bridge.log）。前回は OPENBLAS_NUM_THREADS=1 で python -m pytest -q Tests --ignore=Tests/test_firmware.py が158件合格。一括時 Zig が Unexpected で失敗し、制限環境外で python -m pytest -q Tests/test_firmware.py が2件合格。Robot 両構成と Bridge は -j 1 で成功。前回は154件一括合格（36.56秒、OPENBLAS_NUM_THREADS=1）。Windows のコンパイラ起動失敗とメモリ不足のため Robot は -j 1 で再試行。Robot 2構成と Bridge が成功。App.benchmark.build_info で実生成物の single / dual と共通ソース ID 016fbd59f186e166 を確認（.cache/mode-robot.log、.cache/retry-xiao.log）。以下は過去の試験履歴。前回は Python 123件成功。制限環境で Zig が Unexpected で終了し、ホスト C++ 2件は単独再実行で合格。以下は前回の102件の試験履歴。比較ツールの旧形式限定と評価時の未定義 np を修正。Windows 子プロセス異常後の再実行で Python 100件が合格。Zig がメモリ不足で失敗したホスト2件は python -m pytest -q Tests/test_firmware.py で別途合格（.cache/cpp.log）。模擬26走の原本からの全指標再計算と報告値の不一致検出も確認。ビルドは3構成成功。Robot は未登録鍵の Passive、Bridge は xiao。ローカルの .cache 内に host.log、recheck-motion2350.log、recheck-single.log、recheck-xiao.log がある。ビルド ID は Robot/identity.py によるソース・フラグ由来の値。ファームウェアの真正性や性能の証拠には使わない。

|環境|静的 RAM 使用 B|Flash 使用 B|生成物またはビルド ID|
|---|---:|---:|---|
|Robot motion2350|358696 / 524288|83168 / 1044480|10e6946f760f80b2|
|Robot single|358696 / 524288|82656 / 1044480|355e0c136dce8cd5|
|Bridge xiao|16196 / 237568|121152 / 811008|Bridge/.pio/build/xiao/firmware.hex|

Track と Program は行サイズ・容量が異なる。実設定で再ビルドし、ヒープと両コアのスタック高水位を含めて検証する。12万行のキュー試験はホストの順序確認のみ。120秒実時間試験、校正1秒、1 ms 制御と P99.9 は未測定。

## 失敗と修正

- Robot の初回コンパイルで board 名の競合、variance() の呼出し漏れ、PIO 命令の縮小変換を修正。第三者ライブラリ Crypto 0.4.0 の RNG.cpp にハードウェア乱数源未検出の警告が残る。機体の nonce は SDK の get_rand_32() を使用。実機の乱数特性は未確認。
- Windows の py 起動不可、依存取得制限、コンパイラ異常終了、並列実行時の資源エラーはローカル Python と許可された実行環境、並列数2で再試験。ファイル置換の一時的な WinError 5 は records.py の有限回再試行で対処。
- vision 保存前後の tuple と配列の差は JSON 形式にそろえた。shift 試験で角度積算に約 3.54×10⁻¹⁷ rad の丸めが残った。指令角の正負対称は厳密に確認し、積算のみ 10⁻¹⁴ rad 未満で比較。位置許容差 0.01 mm は維持。修正後の試験失敗なし。

## 次の具体作業

1. [台帳](REVIEW_STATUS.md) の P0-03 から確認。購入モーターの12 V / 24 V 矛盾、電源・遮断手段、エンコーダ信号、IMU 型番と向き、GP29 と VIN SENSE、MAKER-REFLECT 4個の高さ・給電・前方距離、重量、サーボ電源が未確定。タイヤ62 mm、トレッド170 mm、前方70 mm、422.4 count/rev は実測値に置き換えるまで仮説。
2. 駆動電源を切った状態で Passive を使い、押下中起動、連打、GP21、IMU 未接続、動揺、USB の `?` と `c`、白黒 `w` → `b`、手回しの符号と分解能を確認。数値と日時、機体、基板版、設定、電源、測定条件、証拠への参照を台帳に追記する。
3. 同じ配線で single と motion2350 に `t` を送り、各回 GP20 で120秒の受動比較。期限超過・欠落0、P99.9 ≤ 500 µs、最大 < 1000 µs が目標。ADC 逐次と DMA、速度推定器、ログ負荷を比較する。通過後も実負荷試験は別途必要。
4. [README の手順](README.md) で鍵登録後の受信・再送、再接続、停止中の読戻し、復旧を確認。未受信の RAM ログは機体電源断で失われ得る。停止を最優先。HALTED 後は点検と保存済み設定確認まで試走しない。
5. 実測と承認後にのみ、低出力の段階試験、AutoFF 8走、固定条件の基準・候補・独立比較へ進む。試験ごとに初期位置と物理開始を人が確認。実測から制動遅延、保持、ターン、交差点停止、区間別時間を比較。別日・別負荷で再検証する。並列アームと残差・ILC の実機適用は条件待ち。
