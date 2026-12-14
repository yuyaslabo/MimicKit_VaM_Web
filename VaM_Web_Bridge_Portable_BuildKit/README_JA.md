# VaM Web Bridge — Windows Portable (latest supplied source)

このビルドキットは、今回添付された **vam_python_bridge(1).py** と **vam_udp_sender_original(1).py** を**無変更**で組み込んでいます。実行ファイルは含まれません。Windows 上でビルドしてください。

## ビルド

1. WindowsにPython 3とインターネット接続を用意します（ビルド時のみ）。
2. `Build_Portable_ZIP.bat` をダブルクリックします。
3. `portable_output/VaM_Web_Bridge_Windows_Portable_Latest.zip` が生成されます。
4. ZIPを展開して、フォルダ内の `Start_Bridge.bat` から起動します。利用者側にPythonのインストールは不要です。

## 配布フォルダ

```text
VaM_Web_Bridge/
  VaM_Web_Bridge.exe
  Start_Bridge.bat
  bridge_config.json
  g1_vam.calibration.json
  _internal/                 (Python・NumPy・SciPy等)
```

**フォルダ全体を配布してください。** EXE単体では動作しません。

## 設定

`bridge_config.json` をEXEと同じフォルダに置きます。`udp_host`、`vam_leg_scale`、`vam_contact_height_enabled`、`vam_height_tau`、`vam_height_support_force` を編集できます。変更は再起動後に反映されます。`g1_vam.calibration.json` も同じフォルダに保持してください。

## 通信（添付版の仕様そのまま）

- Browser → Bridge: WebSocket 127.0.0.1:8765 (MVR1 / MVR2、MVR2は31ボディの接触支持力を追加)
- Bridge → VaM: UDP 9998 (19CP x 7 floats)
- VaM → Bridge → Browser: UDP 9999 VRH1、UDP 9001 ENV1、UDP 9997 VFC1

BridgeはVaMとの同期・姿勢出力を担当します。Web側の接触外力適用はブラウザ側の実装に依存します。

## 注意

- ビルドにはWindowsが必要です。この環境でのWindows実機テストは未実施です。
- 既存の `.venv` が不適合なら削除して再ビルドしてください。
- 展開したZIPからの実行にもSmartScreenの警告が出る可能性があります。
- 既存の `bridge_config.json` を引き継ぐ場合は設定のバックアップを取ってください。
