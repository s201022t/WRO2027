# 統合レビュー台帳

2026-12-21 更新。着手時の main は 6c5e183。01・02 の対象 1079475、03 の対象 d8f6c8b から着手時まで実装の差分なし。以下は 7850315（23b80b0 に統合）と PR #2（767f777）、PR #3（fd036bd）、PR #4（53c480c）、PR #5（2c5cece）、PR #6（9a66223）、PR #7（d9e9e54）、PR #8（faa6e00）、PR #9（8a5df31）、codex/benchmark-core-mode の変更を合わせた評価。旧指摘は同じ課題の行に統合した。過去資料の実測前の数値は目標・仮説として扱う。

* M は [統合指示書](WRO2027_MASTER_DEVELOPMENT.txt) 冒頭、S は [機体仕様](WRO2027_ROBOT_SPEC.txt) の章。01 は [初回レビュー](WRO2027_CODEX_REVIEW.txt) §1 の同名 ID と付記の章、02 は [追加レビュー](WRO2027_CODEX_REVIEW_02.txt) の章、03 は [統合レビュー](WRO2027_CODEX_REVIEW_03.txt) の見出し。
* **全行とも実機証拠なし、実機未検証。HARDWARE_VERIFIED は0件。** TESTED は記したソフトウェア試験の範囲で合格、IMPLEMENTED は実装・ビルドのみ、OPEN は重要な残件あり、DEFERRED は条件待ち。各行の右端が受入に残る作業。性能改善、走行成功率、競技適合を認定していない。
* ファイル名は Robot/include、Robot/src、App、App/communication、App/learning 以下を適宜省略。手順・ピン・受入目標は [README](README.md)、失敗履歴・再現環境は [引継ぎ](SESSION_HANDOFF.md) を参照。

## 試験の根拠

[README の環境設定](README.md)後、ルートで `python -m pytest -q --tb=short Tests` を実行。**154件一括合格（36.56秒）**。下記の符号は各行の試験コマンドと結果を示す。個別再現は Tests を表のファイルに置換する。

|符号|対象|結果・証拠の範囲|
|---|---|---|
|F|Tests/test_firmware.py|2件合格。C++17 の runtime.cpp と motion.cpp をコンパイル・実行し、C++ 生成の V2 バイナリも Python で照合|
|C|Tests/test_communication.py|18件合格。フレーム破損・分割、排他、再送、部分ファイル、OTA の模擬応答と署名対象|
|S|Tests/test_session.py|38件合格。復旧コピーと再受信の一致、ACK 応答消失、サイズ変更、欠損・破損。オフライン復旧の中断点・破損・再実行、中断取消、別操作の検知、SAVE前の走行順再検査。模擬機体と解析的入力で26走の採用経路、復元、通信・電源・保存障害、条件変更、原本からの指標再計算。報告のハッシュを更新しても誤った指標を検出|
|Q|Tests/test_learning.py と Tests/test_quality.py|19＋27件合格。ログ異常、移行・同時更新、同定、候補、独立評価、時間内訳|
|D|Tests/test_routes.py|8件合格。終端観測別の分布、外部計時の照合・欠測、校正版、複数走行の待ち時間分布、異常停止、全件失敗、重複・混在・破損を確認|
|H|Tests/test_holdout.py|13件合格。P1-02 / P0-ML の App/learning/holdout.py で別セッションの固定 FF 誤差と原本重複排除を確認|
|T|Tests/test_benchmark.py|22件合格。構成の逆転・同種、ソース違い、旧版・不完全・重複マーカーの拒否を含む。P0-HW の App/benchmark.py で単・双の診断差、欠落、条件不一致を確認|
|V|Tests/test_vision.py|7件合格。任意の外部評価処理|
|R| `pio run -d Robot -e motion2350 -j 2` と `pio run -d Robot -e single -j 2` |両方成功。既定 Passive・未登録鍵。実行・書込なし|
|B| `pio run -d Bridge -e xiao -j 2` |成功。既存 Bridge のビルド。BLE 実通信なし|

## 起動・基板・安全

|ID・優先度|根拠|状態|着手時の課題と変更箇所|試験|受入残件|
|---|---|---|---|---|---|
|P0-BOOT|M、S4、01§2|TESTED|main.cpp、safety.h。固定1500回を新規400点の静止窓に変更。分散、ドリフト、動揺時の再取得、2.5秒打切り。停止時の calibrate()、状態遷移、GP20 解放・再押下、通常停止の減力と静止判定、GP21 割込み、FAULT ラッチ、LED と診断を追加|F R|電源断・押下中起動、連打、IMU 未接続・動揺、再校正、LED、起動から READY、校正1秒目標、緊急停止応答・停止距離を現物で測定。温度未取得|
|P0-HW|M、S1–3|IMPLEMENTED|board.h、wheel_counter.pio.h、main.cpp、pipeline.h、platformio.ini。単コア基準を残し Core0 出力専有、Core1 事前計画・ログ・停止中通信。32行 SPSC、世代付き設定二面、進捗・期限監視、PIO 計数、ADC 巡回 DMA 二面と逐次方式、IMU 鮮度、周期集計を用意|F R。12万行のホスト転送と満杯検出のみ|両構成の120秒試験、処理時間、欠落、4逓倍、ADC 整定と時刻差、PWM 干渉、IMU ODR、IRQ・XIP・バス競合、スタック高水位。動的再計画は保留|
|P0-03|01、S1–5、02§9、03ライン|OPEN|settings.h、board.h、transport.h、README。従来の出力禁止を保持。電源・サーボ承認、設定・機体照合と初回手順を追加。自動変更できない出力上限30%、励振20%、速度1200 mm/s、加速度2500 mm/s²、ジャーク30000 mm/s³|F R|12 V 表記と24 V 表の矛盾を購入品で解決。機体重量、3S 電源保護、極性、電流、温度、GP29 と VIN SENSE 競合、実効径・トレッド・左右符号を測定。電圧は未計測。人が承認するまで駆動禁止|

## 取得・反映・復旧

|ID・優先度|根拠|状態|着手時の課題と変更箇所|試験|受入残件|
|---|---|---|---|---|---|
|P0-01|01§2、02§2、03統合|TESTED|分離していた通信と学習を session.py の inspect / collect / tune / verify / restore / recover で統合。機体別排他、物理開始待ち、条件付き checkpoint、永続化後の ACK、再照合、試験と採否の再開。records.py で完全受信済みの bin または part から別フォルダへ復旧。session.py で ACK・評価前に通常受信と復旧コピーを照合|C S Q|実 BLE で全経路、PC 強制終了、機体再起動を確認。別起動の継続は保存結果照合を除き拒否。転送前の機体 RAM は電源断で失われ得る。自動位置復帰なし|
|P0-04|01、02§3、03統合|TESTED|wire.py、records.py、protocol.h、transport.h。既存 CRC と直前応答キャッシュを維持し要求を直列化。通知あふれをエラー化、同一要求再送、機体・起動・走行 ID、全体 CRC、部分再開、読戻しで応答消失を処理|C S F R B|既存 Bridge/src/main.cpp のバッファ飽和、最大448032 B の所要時間、実切断・重複・再接続、UNDO を機体で試す|
|P0-05|01、02§3|IMPLEMENTED|Tools/keygen.py、Tools/upload.py、wire.py、transport.h、.gitignore。鍵生成・USB 登録と失効手順、OTA 開始・各 DATA・終了の署名、オフセット、最終 SHA-256 と再起動後の版照合。PC で起動・版・ファイル・転送位置を固定し、電源断、別更新、END 応答消失・CRC 異常、START / DATA / END の保存エラーを模擬試験|C R B。鍵パスの Git 除外も確認|実鍵登録・失効・更新中断・改変・電源断・USB 復旧。BLE ペアリング、秘匿性、機体の暗号学的認証、乱数品質は未確認|
|P0-06|01§2/4、02§2、03統合|TESTED|従来の proved 単独判定を補い session.py、quality.py、transport.h で21係数の一時 SET と READ、交互比較、独立確認、明示 SAVE、保存世代と CRC 照合、基準全量復元を分離。ファーム別二重スロット|S Q R|実 Flash の破損・電源断、再起動時の最新有効版、悪化時の実機復元、別 PC で再確認|
|P0-07|01、02§4、03学習|TESTED|一律停止から wire.py、session.py、learning/__init__.py、optimize.py で通信再取得、計測不良、性能制約、危険停止を分離。再接続は最大5回。失敗を記録し探索で除外。比較中も各走行の違反で復元、機体異常は HALTED|C S Q|実機故障時のラッチ、臨時設定の手動点検、異なる試験群への失敗情報の適用範囲を確認|

## 機械学習・記録

|ID・優先度|根拠|状態|着手時の課題と変更箇所|試験|受入残件|
|---|---|---|---|---|---|
|P0-02|01、02§1、03学習|TESTED|learning/__init__.py、quality.py。カメラ依存だった Track の車輪距離、ジャイロ、速度 RMSE・MAE、停止、振動、飽和、超過を内部評価に分離。絶対位置、横ずれ、空転量は未測定時 null|S Q V|カメラなし実機での候補反映・再試験、内部ドリフトと独立計測の差|
|P0-ML|M、01§3–5、02§4/6、03学習|TESTED|history.py、learning/__init__.py、quality.py、session.py。全履歴 JSON から SQLite と複合 ID、移行・排他、数値モデル・版・親・環境・原本ハッシュ。基準5走、選択後5対、独立5対、中央値・P95・最大・標準偏差、失敗数・率、改善区間、成功率片側下限。共有評価を verify で再判定|S Q|実ログなし。現行自動比較は同一起動・同一条件内。日・電池・負荷・速度を変えた独立群、必要試行数、別 PC での再現、追加試行による信頼性評価。99%成功の証明なし|
|P1-01|01§3、02§3/6、03時間|TESTED|records.py、logs.py、log_format.h、main.cpp、quality.py、session.py。既存の時刻・有限性検査に下限・総時間・原本照合を追加。V1 読込、V2 の区間、位相、遷移、実測速度、ライン、サーボ。走行別 analysis に区間別の位相・飽和時間と接続別の待ち時間、記録間隔、終端の観測有無を出力。並行時間は内数。1 ms と20 ms で時間合計を照合。App/routes.py で条件別の区間時間分布と走行失敗率を集計。--timing で終端観測別に独立計時との差・対象割合・欠測件数を記録。最終行のみの動作は評価拒否|C S Q D F R|間引き中の短いイベント・時刻誤差と最終行欠落を外部計時で確認。専用の異常前後リングと各行の連番は未実装|
|P1-02|01、02§4|TESTED|logs.py、sysid.py、holdout.py。補間前の出力上限・極性・途切れ・波形と全行のピークを検査。物理 FF 非負ロバスト回帰の4走＋低振幅4走を維持。21/31/41 ms 窓、遅延、特異値、係数区間、残差自己相関、走行別誤差を追加|Q|正逆、左右、負荷、速度、別日、電源条件で独立検証。摩擦・不感帯・温度補正は測定待ち。初回 FF は人が確認|
|P1-03|01§4、02§4|TESTED|sysid.py。軸別範囲だけの判定に近傍支持と補正変化率制限を追加。試行単位の残差比較はオフライン限定|Q|閉ループ改善を確認するまで機体転送は保留。採用時にテーブル誤差、周期、メモリを評価|
|P1-04|01§4、02§4|TESTED|optimize.py、session.py。従来の単変数から同一群1〜4変数の正規化・制約付き探索を追加。基準近傍、変更幅、予算、禁止点、同予算のランダム比較|Q S|固定制御、物理 FF、単変数、多変数、ランダムを同予算・実条件で比較。段階の選択はプランごと|
|P1-05|01、02§4|TESTED|optimize.py、learning/__init__.py。直線 ILC の条件・軌道照合とカメラなしの車輪誤差、低域化・忘却・上限。検証走行で再学習しない|Q|各反復の独立改善と停止条件を確認するまで解析限定。空転量は不明|

## 走行・競技・保守

|ID・優先度|根拠|状態|着手時の課題と変更箇所|試験|受入残件|
|---|---|---|---|---|---|
|P1-06 / P1-CTRL|01、M、S2、03旋回|TESTED|control.h、motion.h、estimation.h。固定80 ms から精密80 ms、短縮30 ms、通過、明示の限時 PD 保持を分離。直線・角度の予測制動、速度・カウント・角速度の静止判定、可変窓を追加|F R|仮の遅延8 ms と減速度、速度推定比較、飽和・反転・外乱、電流・発熱、滑り・保持解除を測る。電気的ブレーキは未確定|
|P1-MOTION|M、01§7F、03旋回/時間|TESTED|motion.h、blend.h、trajectory.h、program.h。既存 API を保ち直線限定の接続から境界速度の前後走査、平滑な円弧・shift・ライン接続へ拡張。spin や不適合な通過を拒否|F R。左右30/45/90/180度の指令列と端点、制約|500 mm→90度→500 mm、直線→円弧→直線、shift、ライン停止で既存方式と所要時間、精度、逆転、振動、中心ずれ、失敗率を比較|
|P1-LINE（02ではP0）|S3–4、M、02§5、03ライン|TESTED|line.h、motion.h、main.cpp。中央2個の MiddlePD を標準化。両極性の白黒校正、外側履歴、持続端値、距離・ヒステリシス、消失・再捕捉、検出遅延と前方距離を考慮。左右交互で Cross に昇格させない。通常後進を維持|F Q R|型番、高さ、25 mm 幅・間隔、前方70 mm、照明別横走査、斜め進入、隣接分岐、車軸停止を実測。T字と十字の確定分類・教師なし自動調整はしない|
|P1-ARM|M、03旋回|DEFERRED|motion.h、settings.h。逐次実行と電源承認、ログを維持。並列化は保留|F R。並列試験なし|機械干渉、電流、保持反力、完了検知と安全姿勢が確認できた場合に限定|
|P1-VISION|01§7F、03映像|DEFERRED|App/vision/measure.py の保存形式を修正。外部評価は任意。旧映像の未校正区間は教師に使わない|V Q|必要時のみ校正済み独立計測を行う|
|P1-RULES|S5、02§7/9、03統合|DEFERRED|settings.h、main.cpp、README。練習と固定 Program、wireless=false、XIAO 停止手順を分離|R B は練習用のみ|2027年国内正式規則の公開後に寸法・電源・時間・通信・AI 利用等を照合し、PC なし・無線停止を実機確認|
|P0-MGMT|M管理、01§5–7、02§6/8、03管理|TESTED|表題のみだった README を拡充。AGENTS、台帳、引継ぎ、requirements.txt、Tools/env.ps1、.github/workflows/ci.yml、Tests を整備|F C S Q V R B。ローカル実行|PR #2〜#8 の CI は全件成功。追加分の CI、別 PC のクリーン環境と実測証拠の登録は未確認。鍵・大量原本は Git から除外|
