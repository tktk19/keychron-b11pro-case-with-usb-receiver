# Keychron B11 Pro 折りたたみケース

Keychron B11 Pro (折りたたみキーボード) を折りたたんだまま、USB-A の 2.4GHz レシーバー (ドングル) と一緒に入れる、3D プリント用のケース。

## 言葉

- **このプロジェクトでの返答・応答・コメント・コミットの本文の説明は、すべて日本語で書く。**
- スクリプトのコメント・docstring も日本語 (やさしい言い回し。例: 「穴をあける」「すき間」「当たり」)。

## フォルダ

- `3DModel/Case/` — ケースの build123d スクリプトと、出した STL。詳しくはそのフォルダの CLAUDE.md。
- `ActualPhotos/` — 実物の写真・参考画像。**git には入れない** (.gitignore 済み)。寸法を写真から取るときに使う。
- `.claude/skills/case-fit-check/` — ケースに実物モデルを置いて当たりを確かめる手順 (SKILL)。



## 決まりごと

- 寸法は mm。実測した値には「(実測)」、まだ測っていない仮の値には「★未計測」とコメントを付ける。
  測ってほしい所があれば、遠慮せずにユーザーに言う。
- ケースの形を変えたら、STL を出す前に必ず当たりを確かめる (`case-fit-check` の SKILL)。
- 刷る前に、試し刷り (`*_FitTest.stl`) で合わせを確かめてから本番を刷る流れにする。
- スクリプトは `uv run` で動く 1 ファイル (先頭の `# /// script` に依存を書く)。
- GitHub: https://github.com/tktk19/keychron-b11pro-case-with-usb-receiver (main)
