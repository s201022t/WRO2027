# 統合レビュー台帳

基点は main 6c5e183。01 は WRO2027_CODEX_REVIEW.txt、02 と03 は同名末尾 _02、_03。01・02の対象1079475、03の対象d8f6c8bから基点までソース差分なし。統合指示書冒頭をM、WRO2027_ROBOT_SPEC.txtをSとする。02・03は番号または見出しで相互参照する。変更箇所は Robot/include/ と App/learning/ を省略する。重複指摘は同じ行に集約。

OPEN は未対応または部分対応、IMPLEMENTED は実装のみ、TESTED は記載したソフト試験の範囲、HARDWARE_VERIFIED は実測証拠あり、DEFERRED は条件待ち。全項目で実機証拠なし、実機未検証。着手時は全試験未実施。

|ID・優先度|根拠|状態|基点の実装・問題点と受入残件|
|---|---|---|---|
|P0-BOOT|M, S4|OPEN|Robot/src/main.cpp, board.h, safety.h に開始ラッチとGP21中断あり。固定1500回校正、状態・再校正・起動時間と通常停止を改善。|
|P0-HW|M, S1–3|OPEN|board.h, wheel_counter.pio.h にPIO/PWM、逐次ADC。単コア。資源、配線、周期、鮮度、メモリ、負荷を検証。|
|P0-01|01§2,02§2,03統合|OPEN|communication と learning が分離。CLI、再開、電源断処理、物理再試験が必要。|
|P0-02|02§1,03学習|OPEN|__init__.py, optimize.py はカメラ前提。内部評価と外部評価を分離。|
|P0-03|S1–5,02§9|IMPLEMENTED|settings.h は Passive と出力禁止。実測初期設定手順、電源・極性・停止確認が必要。|
|P0-04|02§3,03統合|OPEN|wire.py と transport.h にCRC、直前応答キャッシュあり。排他、通知欠落、書込応答消失、再開、Bridgeを検証。|
|P0-05|02§3|OPEN|Ed25519 とOTA最終SHA256あり。鍵生成・登録・復旧手段とDATA認証が不足。|
|P0-06|01§2/4,02§2,03統合|OPEN|transport.h の proved は走行成功だけ。交互比較、読戻し、採用/復元を区別。|
|P0-07|02§4,03学習|OPEN|optimize.py は一律探索停止。失敗分類、制約違反記録、再試行上限を追加。|
|P0-ML|01§3–5,02§4/6,03学習|OPEN|__init__.py は履歴JSONとローカル選択。複合ID、共有、独立検証、比較分布が必要。|
|P1-01|01§3,02§3/6,03時間|OPEN|logs.py, records.py は時刻上限と有限性、部分再開あり。全体照合、版、区間・時間内訳を追加。|
|P1-02|02§4|OPEN|sysid.py は非負回帰と4+4本、31点窓。遅延・窓感度・不確かさ・別日負荷を評価。|
|P1-03|02§4|OPEN|sysid.py は残差4種の試行単位CV。未観測組合せ、変化率と独立閉ループ比較が必要。|
|P1-04|02§4|OPEN|optimize.py は単変数GP。安全域内の段階的多変数候補と同予算比較が必要。|
|P1-05|02§4|OPEN|optimize.py のILCは解析のみ。カメラなし条件照合、独立改善確認。|
|P1-06 / P1-CTRL|M, S2,03旋回|OPEN|control.h, estimation.h にPI、固定80ms、複数推定器。予測制動、静止判定、限定保持、停止時電流・温度。|
|P1-MOTION|M,03旋回/時間|OPEN|motion.h, trajectory.h は同方向直線のみ接続。shift、ターン、境界連続性、実測時間差を検証。|
|P1-LINE（02はP0）|S3–4,02§5,03ライン|OPEN|line.h はCentroid、極性固定、左右変化でCross。中央PD、距離、ヒステリシスと軸停止を確認。|
|P1-ARM|M,03旋回|DEFERRED|motion.h は逐次。電源、機械干渉、保持、完了検知の確認後に並列化判断。|
|P1-VISION|01§7F,03映像|DEFERRED|App/vision は外部検証用。映像を教師・実測値に使わない。|
|P1-RULES|S5,02§7/9|DEFERRED|settings.h のwireless、練習/競技分離と正式2027国内規則公開後の照合。|
|P0-MGMT|M管理,01§5–7,02§6/8,03管理|OPEN|README は表題のみ。CIなし。手順、回帰、自動ビルド、手戻り時の記録。|
