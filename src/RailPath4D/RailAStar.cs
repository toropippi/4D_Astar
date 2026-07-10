using System.Collections.Generic;
using System.Threading;
using static RailPath4D.RailConst;

//4次元A*探索本体。状態 = (x, y, z, タイル種)。
//「ダイクストラと言いつつA*」(原本コメント)で、整数コスト+バケットキューで高速化している。
//
//移植元: ParamegaFactory Assets/Scripts/Road/Djk.cs (クラス名Djk、メソッド名dk等)
//アルゴリズム・テーブル・ビット演算は原本と同一(識別子のリネームと定数化のみ)。
//唯一の機能差分は Search() 内の「順方向+逆方向」設置判定(※修正 コメント参照)。

namespace RailPath4D
{
    public class RailAStar
    {
        //bestCost[x, y, z, tile] = その状態への暫定最短距離 (原本のddmy)
        public int[,,,] bestCost = new int[SizeX, SizeY, SizeZ, TileTypeCount];
        List<int> touchedStates = new List<int>();//bestCostを書き換えた状態のメモ。次回探索時の高速初期化用 (原本のddmy_valslist)

        //バケットキュー: openBuckets[f値] に f=g+h が同じノードを積む。整数コストなのでこれで優先度順に処理できる。
        //BucketCountがf値の上限 = 探索できる経路コストの上限(それ以上の経路は「なし」扱い)
        const int BucketCount = 2048;
        List<Vector2Int>[] openBuckets = new List<Vector2Int>[BucketCount];//要素: x=g値(実距離), y=PackStateした状態 (原本のdjklist)
        int[] bucketNonEmpty = new int[BucketCount];//そのバケットが使用中か (原本のlistactv)
        int minActiveBucket;//非空バケットが最初に現れる位置 (原本のlistactv_min)

        public int nodesExpanded;//キューに積んだノード数。デバッグ・計測用 (原本の__addcnt)

        //探索を外から中断するためのトークン(原本と同じ仕組み。差し替えてCancel()する)
        public CancellationTokenSource tokenSource;


        public RailAStar()
        {
            tokenSource = new CancellationTokenSource();

            for (int i = 0; i < BucketCount; i++)
                openBuckets[i] = new List<Vector2Int>();

            for (int x = 0; x < SizeX; x++)
                for (int y = 0; y < SizeY; y++)
                    for (int z = 0; z < SizeZ; z++)
                        for (int t = 0; t < TileTypeCount; t++)
                            bestCost[x, y, z, t] = Unreached;
        }

        //次の探索のための初期化。前回の探索で触った状態だけを戻すので全初期化より速い。
        //Search()のたびに必ず呼ぶこと(原本のDjkMemInit)
        public void ResetForNextSearch()
        {
            nodesExpanded = 0;
            for (int i = 0; i < touchedStates.Count; i++)
            {
                var (x, y, z, t) = UnpackState(touchedStates[i]);
                bestCost[x, y, z, t] = Unreached;
            }
            touchedStates.Clear();

            for (int i = 0; i < BucketCount; i++)
            {
                if (bucketNonEmpty[i] != 0)
                    openBuckets[i].Clear();
                bucketNonEmpty[i] = 0;
            }
        }

        //探索範囲内か。x,zは外周1マスを除く(隣接セル参照が配列外に出ないようにするため)
        public bool IsInsideSearchArea(int x, int y, int z)
        {
            int ok = 0;
            if ((x >= 1) & (x < SizeX - 1)) ok++;
            if ((y >= 0) & (y < SizeY)) ok++;
            if ((z >= 1) & (z < SizeZ - 1)) ok++;
            return (ok == 3);
        }

        //状態(x,y,z,タイル種)を1つのintに圧縮 (原本のexchange4Dto1D)
        public int PackState(int x, int y, int z, int tile)
        {
            return x + y * SizeX + z * SizeX * SizeY + SizeX * SizeY * SizeZ * tile;
        }

        //PackStateの逆変換 (原本のexchange1Dto4D)
        public (int x, int y, int z, int tile) UnpackState(int packed)
        {
            int tile = packed / (SizeX * SizeY * SizeZ);
            packed %= (SizeX * SizeY * SizeZ);
            int z = packed / (SizeX * SizeY);
            packed %= (SizeX * SizeY);
            int y = packed / SizeX;
            int x = packed % SizeX;
            return (x, y, z, tile);
        }


        //--------------------------------------------------------------------
        // 設置可否判定
        //--------------------------------------------------------------------

        //坂の頭上を占有する仮想ブロック(64-67)か
        static bool IsSlopeHeadBlock(int blockId)
        {
            return (blockId >= SlopeHeadBlockId) & (blockId < SlopeHeadBlockId + 4);
        }

        //直線系タイル(斜め成分の出口を持たない)を置けるか: セルが空ならOK。1/4占有フラグは影響しない
        bool CanPlaceStraight(int x, int y, int z, int[,,] map)
        {
            int cell = map[x, y, z];
            if (cell >= BuildingBlockIdStart) return false;//ビル
            return ((cell & BlockIdMask) == EmptyBlockId);
        }

        //斜め出口(+x+z方向)を持つタイルを置けるか。
        //  ・自セルが空、かつ+x+z角(CornerNE)が他の斜め線路に占有されていないこと
        //  ・出口が通る2つの脇セル(+x側と+z側)がビルでなく、向きが競合する坂(またぐ形になる坂)や
        //    坂頭上ブロックでもないこと
        bool CanPlaceDiagNE(int x, int y, int z, int[,,] map)
        {
            int cell = map[x, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            if ((cell & (BlockIdMask | CornerNE)) != EmptyBlockId) return false;

            //+x側の脇セル
            cell = map[x + 1, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 24) return false;//坂+x
            if (cell == 27) return false;//坂-z
            if (cell == 28) return false;//坂-x
            if (cell == 31) return false;//坂+z
            if (IsSlopeHeadBlock(cell)) return false;

            //+z側の脇セル
            cell = map[x, y, z + 1];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 25) return false;
            if (cell == 26) return false;
            if (cell == 29) return false;
            if (cell == 30) return false;
            if (IsSlopeHeadBlock(cell)) return false;

            return true;
        }

        //斜め出口(-x+z方向)版。構造はCanPlaceDiagNEと同じ
        bool CanPlaceDiagNW(int x, int y, int z, int[,,] map)
        {
            int cell = map[x, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            if ((cell & (BlockIdMask | CornerNW)) != EmptyBlockId) return false;

            cell = map[x - 1, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 25) return false;
            if (cell == 27) return false;
            if (cell == 29) return false;
            if (cell == 31) return false;
            if (IsSlopeHeadBlock(cell)) return false;

            cell = map[x, y, z + 1];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 24) return false;
            if (cell == 26) return false;
            if (cell == 28) return false;
            if (cell == 30) return false;
            if (IsSlopeHeadBlock(cell)) return false;

            return true;
        }

        //斜め出口(-x-z方向)版
        bool CanPlaceDiagSW(int x, int y, int z, int[,,] map)
        {
            int cell = map[x, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            if ((cell & (BlockIdMask | CornerSW)) != EmptyBlockId) return false;

            cell = map[x - 1, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 25) return false;
            if (cell == 26) return false;
            if (cell == 29) return false;
            if (cell == 30) return false;
            if (IsSlopeHeadBlock(cell)) return false;

            cell = map[x, y, z - 1];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 24) return false;
            if (cell == 27) return false;
            if (cell == 28) return false;
            if (cell == 31) return false;
            if (IsSlopeHeadBlock(cell)) return false;

            return true;
        }

        //斜め出口(+x-z方向)版
        bool CanPlaceDiagSE(int x, int y, int z, int[,,] map)
        {
            int cell = map[x, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            if ((cell & (BlockIdMask | CornerSE)) != EmptyBlockId) return false;

            cell = map[x + 1, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 24) return false;
            if (cell == 26) return false;
            if (cell == 28) return false;
            if (cell == 30) return false;
            if (IsSlopeHeadBlock(cell)) return false;

            cell = map[x, y, z - 1];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= BlockIdMask;
            if (cell == 25) return false;
            if (cell == 27) return false;
            if (cell == 29) return false;
            if (cell == 31) return false;
            if (IsSlopeHeadBlock(cell)) return false;

            return true;
        }

        //坂タイル(24-31)を置けるか。
        //  ・自セル: 空、または「坂がまたぐ2つの角の1/4占有だけが立った空セル」、または同じ向きの坂頭上ブロック
        //  ・頭上セル(y+1): 空、または向きの合う坂タイル(最上層なら無条件OK)
        bool CanPlaceSlope(int x, int y, int z, int tile, int[,,] map)
        {
            int okCount = 0;
            //坂の向き(0-3)から、共存できる1/4占有角ビットを求める(原本の式そのまま)
            int t = (tile - 24) % 4;
            t = (t / 2) + (t % 2) * 2 + 3;
            int allowedCorner0 = (1 << (t % 4 + 10)) + EmptyBlockId;
            int allowedCorner1 = (1 << ((t + 1) % 4 + 10)) + EmptyBlockId;
            int slopeDir = tile % 4;

            int cell = map[x, y, z];
            if (cell >= BuildingBlockIdStart) return false;
            cell &= (BlockIdMask | CornerMask);
            if ((cell == EmptyBlockId) |
                (cell == allowedCorner0) | (cell == allowedCorner1) |
                (cell == SlopeHeadBlockId + slopeDir)) okCount = 1;

            if (y < SizeY - 1)//最上層でなければ頭上を確認
            {
                cell = map[x, y + 1, z];
                if (cell >= BuildingBlockIdStart) return false;
                cell &= BlockIdMask;
                if ((cell == EmptyBlockId)
                | (cell == 24 + slopeDir)
                | (cell == 28 + slopeDir)) okCount++;
            }
            else
            {
                okCount++;
            }
            return (okCount == 2);
        }

        //タイルを(x,y,z)に置けるか判定する。IsInsideSearchAreaを先に通しておくこと(隣接セルを参照するため)
        //(原本のChkSetting)
        public bool CanPlaceTile(int x, int y, int z, int tile, int[,,] map)
        {
            switch (tile)
            {
                //直線と、出口が直線方向のカーブ
                case 0:
                case 1:
                case 2:
                case 3:
                case 9:
                case 11:
                case 12:
                case 14:
                case 17:
                case 19:
                case 21:
                case 23:
                    return CanPlaceStraight(x, y, z, map);
                //斜め+x+zと、出口が+x+z方向のカーブ
                case 4:
                case 8:
                case 16:
                    return CanPlaceDiagNE(x, y, z, map);
                //斜め-x+z系
                case 6:
                case 10:
                case 22:
                    return CanPlaceDiagNW(x, y, z, map);
                //斜め-x-z系
                case 5:
                case 13:
                case 20:
                    return CanPlaceDiagSW(x, y, z, map);
                //斜め+x-z系
                case 7:
                case 15:
                case 18:
                    return CanPlaceDiagSE(x, y, z, map);
                //坂
                case 24:
                case 25:
                case 26:
                case 27:
                case 28:
                case 29:
                case 30:
                case 31:
                    return CanPlaceSlope(x, y, z, tile, map);
                default:
                    return false;
            }
        }


        //--------------------------------------------------------------------
        // A*
        //--------------------------------------------------------------------

        //ゴールまでの推定距離(admissible: 実距離を超えない)。
        //斜め移動を1マスあたりCostCurve(12)で見積もる(実際は14)ことで過小評価を保っている
        int Heuristic(int x, int y, int z, int gx, int gy, int gz)
        {
            int estimate = 0;

            int dx = x > gx ? x - gx : gx - x;
            int dy = y > gy ? y - gy : gy - y;
            int dz = z > gz ? z - gz : gz - z;

            //dxとdzを「まっすぐ進む距離(straightRun)」と「斜めに進む距離(diagRun)」に分解
            int straightRun;
            int diagRun;
            if (dx < dz)
            {
                straightRun = dz - dx;
                diagRun = dx;
            }
            else
            {
                straightRun = dx - dz;
                diagRun = dz;
            }

            if (dy <= straightRun)
            {
                //高低差は直進区間の中で坂(11)として消化できる
                estimate += CostSlope * dy;
                straightRun -= dy;
                estimate += CostStraight * straightRun;
                estimate += CostCurve * diagRun;//斜め分は12/マスで過小評価
            }
            else
            {
                estimate += CostSlope * straightRun;
                dy -= straightRun;
                if (dy <= diagRun * 2)
                {
                    estimate += CostSlope * dy;
                    estimate += CostCurve * (diagRun * 2 - dy) / 2;
                }
                else
                {
                    estimate += CostSlope * dy;
                }
            }

            return estimate;
        }


        //A*を実行し、bestCostに各状態への最短距離を書き込む。経路の取り出しはPathRecovery.RecoverPath()で行う。
        //事前にResetForNextSearch()を呼ぶこと。
        //startTile/goalTileには向きを表すタイルID(直線・斜めの0-7)を渡す (原本のdk。引数名はstartvecID/endvecID)
        public void Search(int sx, int sy, int sz, int gx, int gy, int gz, int startTile, int goalTile, int[,,] map)
        {
            bool IsGoalState(int x, int y, int z, int tile)
            {
                if (gx != x) return false;
                if (gy != y) return false;
                if (gz != z) return false;
                if (goalTile != tile) return false;
                return true;
            }

            int startF = Heuristic(sx, sy, sz, gx, gy, gz);
            //出発状態を登録
            openBuckets[startF].Add(new Vector2Int(0, PackState(sx, sy, sz, startTile)));
            bestCost[sx, sy, sz, startTile] = 0;
            touchedStates.Add(PackState(sx, sy, sz, startTile));
            bucketNonEmpty[startF] = 1;
            minActiveBucket = startF;

            //出発状態=ゴール状態なら終了
            if ((sx == gx) & (sy == gy) & (sz == gz) & (startTile == goalTile))
                return;

            int goalReached = 0;
            for (int f = 0; ;)
            {
                //次の非空バケット(=次に小さいf値)を探す
                for (; minActiveBucket < BucketCount; minActiveBucket++)
                {
                    if (bucketNonEmpty[minActiveBucket] != 0) break;
                }
                f = minActiveBucket;
                if (f == BucketCount) break;//全バケット空=到達可能な経路なし

                for (int i = 0; i < openBuckets[f].Count; i++)//展開中にも同じバケットへ追記され得るのでCountは都度評価
                {
                    Vector2Int node = openBuckets[f][i];
                    int g = node.x;
                    var (x, y, z, tile) = UnpackState(node.y);

                    //このタイルから遷移できる全タイルを試す
                    int group = TileTable.NextGroupOf[tile];
                    for (int k = 0; k < 5; k++)
                    {
                        int nextTile = TileTable.NextTilesByGroup[group, k];
                        if (nextTile == -1) break;

                        int dy = 0;
                        if ((tile >= 24) & (tile < 28)) dy++;//上り坂から出ると1段上がる
                        int nx = x + TileTable.EntryDelta[nextTile, 0];
                        int ny = y + dy + TileTable.EntryDelta[nextTile, 1];
                        int nz = z + TileTable.EntryDelta[nextTile, 2];
                        int nextG = g + TileTable.EntryDelta[nextTile, 3];

                        if (IsInsideSearchArea(nx, ny, nz) == false) continue;
                        if (bestCost[nx, ny, nz, nextTile] <= nextG) continue;//既により短い経路がある

                        //次がゴール状態そのものなら即確定(最後のタイルは決め打ちなので設置判定なし。
                        //  ゴールへの接続コストは固定なため、これより後のバケットから短くつながることはない)
                        if (IsGoalState(nx, ny, nz, nextTile))
                        {
                            bestCost[nx, ny, nz, nextTile] = nextG;
                            touchedStates.Add(PackState(nx, ny, nz, nextTile));
                            goalReached = 1;
                            break;
                        }

                        //設置できるならキューへ追加。
                        //※修正: 復元DFS(PathRecovery)と同じ「順方向+逆方向」の設置判定にする(坂24以上は順方向のみ)。
                        //  原作は順方向のみで復元側より判定が甘く、「探索は最短距離を確定するのに復元が全パターン
                        //  弾かれて経路なしになる」ケースがあった(例: 斜め入りカーブ12の角占有ビット競合)。
                        //  この修正で探索が確定する距離=実際に敷ける経路の距離になり、復元のバックトラックもほぼ消える。
                        if (CanPlaceTile(nx, ny, nz, nextTile, map)
                            && ((nextTile >= 24) || CanPlaceTile(nx, ny, nz, nextTile ^ 1, map)))
                        {
                            bestCost[nx, ny, nz, nextTile] = nextG;
                            touchedStates.Add(PackState(nx, ny, nz, nextTile));
                            int h = Heuristic(nx, ny, nz, gx, gy, gz);
                            if (h + nextG >= BucketCount) continue;//経路コストが上限超え
                            openBuckets[h + nextG].Add(new Vector2Int(nextG, PackState(nx, ny, nz, nextTile)));
                            nodesExpanded++;
                            if (h + nextG < minActiveBucket) minActiveBucket = h + nextG;
                            bucketNonEmpty[h + nextG] = 1;
                        }
                    }
                    if (goalReached == 1) break;
                }

                if (goalReached == 1) break;
                openBuckets[f].Clear();
                bucketNonEmpty[f] = 0;
                if (tokenSource.Token.IsCancellationRequested) break;//外部からの中断
            }
        }
    }
}
