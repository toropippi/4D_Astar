# RailPath4D — 4次元A*経路探索ライブラリ

A列車で行こう風の線路敷設のための経路探索エンジン。状態を **(x, y, z, タイル種)** の4次元で扱い、

- **90度には曲がれず、45度ずつ曲がる**(遷移テーブルに90度遷移が存在しない)
- **斜め線路はマスを専有せず、隣接マスの角1/4だけを占有する**(だから斜め線同士を高密度に並走させられる)
- **坂で何階層でも立体交差できる**
- **始点・終点の進入方向を指定できる**(必要ならUターンループを自動で組む)
- 返ってきた経路は**そのまま全タイル設置可能なことが保証**されている(復元時に仮設置検証済み)

80×32×80のマップで1回の探索は最悪でも数十ms(障害物28%の全域横断で約70ms)。
ゲーム ParamegaFactory の道路敷設アルゴリズムを、Unity非依存の netstandard2.1 ライブラリとして抽出したもの。

## 構成

```
├── RailPath4D.sln
├── src/RailPath4D/
│   ├── RailAStar.cs       探索本体(A*+バケットキュー)と設置可否判定
│   ├── PathRecovery.cs    経路復元(仮設置しながらのバックトラック)
│   ├── TileTable.cs       32種のタイル定義テーブル(遷移・逆引き・1/4占有パターン)
│   ├── RailConst.cs       マップサイズ・セル値ビットレイアウト・コスト等の定数
│   ├── RailPathFinder.cs  入口となるファサード
│   └── Vectors.cs         Vector2Int/Vector3Int(UnityEngine非依存の代替)
└── tests/SanityTests/     自己完結テスト(dotnet run で実行)
```

## 使い方

```csharp
using RailPath4D;

var finder = new RailPathFinder();

// マップ: int[80, 32, 80]。全セル空(EmptyBlockId)で初期化
int[,,] map = RailPathFinder.CreateEmptyMap();
map[20, 5, 15] = RailConst.BuildingBlockIdStart; // 障害物(ビル)を置く例

// (10,5,10) から +z向き(タイル0)で出発し、(10,5,30) に +z向きで到達する経路
List<int> path = finder.FindPath(
    new Vector3Int(10, 5, 10), startTile: 0, startBlockId: 0,
    new Vector3Int(10, 5, 30), goalTile: 0, goalBlockId: 0,
    map);

// pathは終点→始点の順の圧縮値リスト。Decodeで(x,y,z,タイル種)に展開
foreach (var c in finder.Decode(path))
    Console.WriteLine($"({c.x},{c.y},{c.z}) tile={c.tile}");
```

- 経路が見つからない場合、戻り値は空 or 1要素(終点のみ)。`path.Count >= 2` が成功判定
- `RailAStar`/`PathRecovery` を直接使う場合の手順:
  `search.ResetForNextSearch()` → `search.Search(...)` → `recovery.RecoverPath(...)`(同一インスタンスを毎回この順で使い回す)
- 探索を外部から中断するには `finder.search.tokenSource` を差し替えて `Cancel()`(探索のみ有効。復元には効かない)
- x, z の外周1マスは探索対象外(隣接セル参照のため)

## 仕様

### 状態空間

状態は `(x, y, z, tile)` の4次元。`bestCost[SizeX, SizeY, SizeZ, TileTypeCount]` に暫定最短距離が入り、
`PackState / UnpackState` で1つのintに圧縮・展開する。優先度キューは整数コストを利用したバケット式で、
f値(=g+h)の上限2048がそのまま探索できる経路コストの上限になる。

### タイル一覧(32種)

「進入」= 直前のセルからこのタイルのセルへ移動するときの座標変化。コストはセル内経路長。

| ID | 種別 | 進入方向 | 出口方向 | コスト | 設置判定 |
|---:|------|---------|---------|-------:|---------|
| 0 | 直線 | +z | +z | 10 | 直線 |
| 1 | 直線 | -z | -z | 10 | 直線 |
| 2 | 直線 | +x | +x | 10 | 直線 |
| 3 | 直線 | -x | -x | 10 | 直線 |
| 4 | 斜め | +x+z | +x+z | 14 | 斜めNE |
| 5 | 斜め | -x-z | -x-z | 14 | 斜めSW |
| 6 | 斜め | -x+z | -x+z | 14 | 斜めNW |
| 7 | 斜め | +x-z | +x-z | 14 | 斜めSE |
| 8 | カーブ | +z | +x+z | 12 | 斜めNE |
| 9 | カーブ | -x-z | -z | 12 | 直線 |
| 10 | カーブ | +z | -x+z | 12 | 斜めNW |
| 11 | カーブ | +x-z | -z | 12 | 直線 |
| 12 | カーブ | +x+z | +z | 12 | 直線 |
| 13 | カーブ | -z | -x-z | 12 | 斜めSW |
| 14 | カーブ | -x+z | +z | 12 | 直線 |
| 15 | カーブ | -z | +x-z | 12 | 斜めSE |
| 16 | カーブ | +x | +x+z | 12 | 斜めNE |
| 17 | カーブ | -x-z | -x | 12 | 直線 |
| 18 | カーブ | +x | +x-z | 12 | 斜めSE |
| 19 | カーブ | -x+z | -x | 12 | 直線 |
| 20 | カーブ | -x | -x-z | 12 | 斜めSW |
| 21 | カーブ | +x+z | +x | 12 | 直線 |
| 22 | カーブ | -x | -x+z | 12 | 斜めNW |
| 23 | カーブ | +x-z | +x | 12 | 直線 |
| 24 | 上り坂 | +x | +x (y+1へ) | 11 | 坂 |
| 25 | 上り坂 | -x | -x (y+1へ) | 11 | 坂 |
| 26 | 上り坂 | +z | +z (y+1へ) | 11 | 坂 |
| 27 | 上り坂 | -z | -z (y+1へ) | 11 | 坂 |
| 28 | 下り坂 | -x (y-1) | -x | 11 | 坂 |
| 29 | 下り坂 | +x (y-1) | +x | 11 | 坂 |
| 30 | 下り坂 | -z (y-1) | -z | 11 | 坂 |
| 31 | 下り坂 | +z (y-1) | +z | 11 | 坂 |

- ID 0～7 は「向きID」としても使う(FindPathのstartTile/goalTileに渡す値)
- ID 32～63 は分岐ブロック(既設線路への接続時に始点/終点セルが置き換わるID)。探索では扱わず、
  復元時の仮設置(1/4占有パターン)にのみ登場する
- ID 64～67 は上り坂の頭上セルを占有する仮想ブロック(坂の設置時に自動で置かれる)

設置判定の意味:
- **直線**: セルが空ならOK。1/4占有フラグの影響を受けない
- **斜めNE/NW/SW/SE**: セルが空で、出口が通る角の1/4占有フラグが立っておらず、
  出口側の脇2セルがビル・競合する坂・坂頭上ブロックでないこと
  (→ 脇にビルがあると斜めは置けない = ビルの角と角の間をすり抜けることはできない)
- **坂**: セルが空(または共存可能な1/4占有のみ)で、頭上セルも空いていること

### セル値のビットレイアウト(`int[,,] map`)

| 定数 (RailConst) | 値 | 意味 |
|---|---|---|
| `BlockIdMask` | bit 0-9 | ブロックID。`EmptyBlockId`(1023)=空、0～67=線路 |
| `CornerNE/NW/SW/SE` | bit 10-13 (1024/2048/4096/8192) | 斜め線路による1/4占有(角)フラグ |
| (bit 14以降) | — | 色などゲーム側の自由領域。判定時はマスクされ無視される |
| `BuildingBlockIdStart` | 2^18 | これ以上の値はビル(常に通行不可) |
| `Unreached` | 999999999 | bestCostの「未到達」 |
| `CostStraight/Diagonal/Curve/Slope` | 10/14/12/11 | セル内経路長。斜め14≒10√2 |
| `SizeX/SizeY/SizeZ` | 80/32/80 | マップサイズ(変更する場合はここを書き換えて再コンパイル) |
| `SlopeHeadBlockId` | 64 | 坂の頭上仮想ブロックの先頭ID |

### 経路復元(PathRecovery)

単純な親ポインタ辿りではない。復元途中の経路自身の1/4占有が残りの復元の設置可否に影響するため、
ゴール側からタイルを**仮設置(undoログ付き)しながら**バックトラックで「実際に全タイル設置できる最短経路」を
1本選ぶ。関数終了時にマップは必ず原状復帰する。`backtrackStepLimit`(既定100万)を超えると打ち切って
経路なし扱いにする(暴走対策の保険。通常は到達しない)。

## 由来と検証

ParamegaFactoryの `Assets/Scripts/Road/Djk.cs`・`DJKSetRoad.cs` の忠実移植を起点に、
以下の履歴で現在の形になっている。各段階で機械検証済み:

1. **忠実移植**: 原本を無改変+UnityスタブでコンパイルしたものとのA/B比較を約940ケース実施し、
   経路・探索ノード数・最短距離・グリッド全域が完全一致
2. **バグ修正2件**(原本側にも適用済み。コード中の `※修正` コメントが目印):
   - 探索の設置判定が復元より甘く「最短距離は確定するのに復元が全滅して経路なし」になるケース
     → 探索も復元と同じ「順方向+逆方向」判定に統一
   - 復元バックトラックが最悪指数時間(実測90秒超のケース)→ 上の修正で主因を解消し、
     さらにステップ上限を追加。当該ケースは49msで完走するようになった
   - 修正後も修正版原本との一致を152ケースで確認
3. **リファクタ**: 原本由来の識別子(dk/ddmy/keiro等)を意味の通る名前に変更、マジックナンバーを
   `RailConst` に定数化、2クラスに重複していたテーブルを `TileTable` に一元化、未使用コードを削除。
   リファクタ前後でランダム362ケース(グリッド全域比較含む)が完全一致

### 原本(ParamegaFactory)との名前対応

原本のコードと突き合わせる人向けの対訳表:

| 原本 | 本ライブラリ |
|---|---|
| `Djk` (クラス) | `RailAStar` |
| `dk()` | `Search()` |
| `DjkMemInit()` | `ResetForNextSearch()` |
| `ddmy` | `bestCost` |
| `__addcnt` | `nodesExpanded` |
| `chkrange()` | `IsInsideSearchArea()` |
| `exchange4Dto1D/1Dto4D` | `PackState/UnpackState` |
| `ChkSetting()` | `CanPlaceTile()` |
| `SetRoadCheckMain0～5` | `CanPlaceStraight/DiagNE/NW/SW/SE/Slope` |
| `Aastarisk_heuristics()` | `Heuristic()` |
| `djklist / listactv / LISTNUM` | `openBuckets / bucketNonEmpty / BucketCount` |
| `nxtListList / nxtList` | `TileTable.NextGroupOf / NextTilesByGroup` |
| `dxyz` | `TileTable.EntryDelta` |
| `DJKSetRoad` (クラス) | `PathRecovery` |
| `Recover()` | `RecoverPath()` |
| `DFS()` | `Backtrack()` |
| `keiro` | `path` |
| `revList` | `TileTable.PrevTilesOf` |
| `BICachePutRoad()` | `PlaceTileInCache()` |
| `BIdataWrite0_9 / BIdataWrite10_13` | `WriteBlockId / SetCornerBits` |
| `neighborhoodFillListList / neighborhoodList` | `TileTable.CornerPatternOf / CornerPatterns` |
| `CONST.CO.WX/WY/WZ/DJKW` | `RailConst.SizeX/SizeY/SizeZ/TileTypeCount` |
| `EMPTY_BLOCKID / BUILDINGS_BLOCKID` | `RailConst.EmptyBlockId / BuildingBlockIdStart` |
| `road_type / vecID` | `tile / startTile・goalTile` |

### 既知の癖(原本互換のため保存)

`PathRecovery.WriteBlockId` の `cell & mask + blockId` は演算子優先順位により
`cell & (mask + blockId)` と評価される。対象セルが空(下位10bit全部1)のときは意図どおりに
動くため、原本と同一挙動を保つ目的であえて修正していない(コード中にコメントあり)。
始点/終点が既設線路(分岐接続)のときに復元用の仮設置へ旧IDが残る可能性があるが、実害未確認のため保留。

## テスト

```
dotnet run --project tests/SanityTests -c Release
```

遷移の合法性(90度禁止)・コスト整合・1/4占有の回避・坂・到達不能判定など26項目。
