using System.Collections.Generic;
using static RailPath4D.RailConst;

//RailAStar.Search()が書き込んだbestCost(各状態への最短距離)から、実際の経路を1本取り出す。
//
//単純な親ポインタ辿りではない理由(原本コメントの要約):
//  復元途中の経路自身が持つ1/4占有が、残りの復元の設置可否に影響する。
//  そのためタイルを仮設置(undoログ付き)しながらゴール側から始点へ深さ優先で辿り、
//  「実際に全タイルを設置できる最短経路」を選ぶ。行き止まりならバックトラックする。
//  関数終了時にマップ(仮設置)は必ず原状復帰する。
//
//移植元: ParamegaFactory Assets/Scripts/Road/DJKSetRoad.cs (クラス名DJKSetRoad)
//原本からの差分: 識別子リネーム/テーブルのTileTable集約/未使用コード(rnd5List)削除に加え、
//  バックトラックのステップ上限(※修正 コメント)を追加している。
//  また原本のDFS候補順序は「固定シード2930の5進数展開」だったが、これは0,1,2,3,4の順序そのものなので
//  単純なforループに置き換えた(挙動は同一)。

namespace RailPath4D
{
    public class PathRecovery
    {
        RailAStar astar;

        //復元結果。終点→始点の順でPackStateされた値が入る (原本のkeiro)
        List<int> path = new List<int>();

        //バックトラック用の状態 (原本のSTARTV3LOCAL/STARTBLOCKID/bflag)
        Vector3Int startPos;
        int startBlockId;
        bool pathCompleted;

        //※修正: バックトラックの暴走対策。
        //  同着最短経路が大量にあるマップで復元が最悪指数時間になるため、ステップ数に上限を設ける。
        //  上限に達したら打ち切って「経路なし」扱いにする(原本は無制限=ハングし得た)。
        //  RailAStar側の順+逆判定の修正によりバックトラック自体がほぼ発生しなくなったため、通常は到達しない保険。
        public int backtrackStepLimit = 1000000;
        int backtrackSteps;
        bool backtrackAborted;


        public PathRecovery(RailAStar astar)
        {
            this.astar = astar;
        }


        //ゴール側から始点へ1タイルずつ辿る深さ優先探索 (原本のDFS)
        //depth: 再帰の深さ(=pathに積んだタイル数)。remainingCost: この状態のbestCost値
        void Backtrack(int depth, int x, int y, int z, int tile, int remainingCost, int[,,] map, List<(int depth, Vector3Int pos, int oldValue)> undoLog)
        {
            //※修正: ステップ上限による打ち切り(pathへの追加前に判定するので状態は壊れない。
            //  マップの巻き戻しはRecoverPath末尾の全復元ループが行う)
            if (backtrackAborted) return;
            if (++backtrackSteps > backtrackStepLimit) { backtrackAborted = true; return; }

            if (depth != 0)//終点タイル(depth=0)はRecoverPathが登録済み
            {
                path.Add(astar.PackState(x, y, z, tile));
                PlaceTileInCache(new Vector3Int(x, y, z), tile, map, depth, undoLog);
            }

            remainingCost -= TileTable.EntryDelta[tile, 3];
            if (remainingCost == 0)//次は始点で確定
            {
                path.Add(astar.PackState(startPos.x, startPos.y, startPos.z, startBlockId));
                pathCompleted = true;
                return;
            }
            //タイル種から直前セルの座標が一意に決まる
            var prev = new Vector3Int(x - TileTable.EntryDelta[tile, 0], y - TileTable.EntryDelta[tile, 1], z - TileTable.EntryDelta[tile, 2]);

            for (int k = 0; k < 5; k++)
            {
                int prevTile = TileTable.PrevTilesOf[tile, k];
                if (prevTile == -1) continue;
                int stepDown = 0;
                if ((prevTile >= 24) & (prevTile < 28))//直前が上り坂なら1段下を見る
                {
                    if (prev.y == 0) continue;
                    stepDown = 1;
                }
                //bestCostが「残り距離」と一致するタイルだけが最短経路上の候補
                if (astar.bestCost[prev.x, prev.y - stepDown, prev.z, prevTile] != remainingCost) continue;

                //設置判定。坂以外は逆方向のタイルも一緒に判定する
                //(逆から埋めていく都合で順方向判定だけではカバーしきれないため。原本コメント準拠)
                bool placeable;
                if (prevTile < 24)
                {
                    placeable = astar.CanPlaceTile(prev.x, prev.y, prev.z, prevTile, map)
                             && astar.CanPlaceTile(prev.x, prev.y, prev.z, prevTile ^ 1, map);
                }
                else
                {
                    placeable = astar.CanPlaceTile(prev.x, prev.y - stepDown, prev.z, prevTile, map);
                }

                if (placeable)//置けても、この先で詰まる可能性があるので全候補を試す
                {
                    Backtrack(depth + 1, prev.x, prev.y - stepDown, prev.z, prevTile, remainingCost, map, undoLog);
                    if (pathCompleted) return;
                }
            }

            //全候補が行き止まり → この再帰で行った仮設置を巻き戻して1つ前に戻る
            path.RemoveAt(depth);
            for (int i = undoLog.Count - 1; i >= 0; i--)
            {
                var (d, pos, oldValue) = undoLog[i];
                if (d != depth) break;//これ以降は自分の深さの分だけ
                map[pos.x, pos.y, pos.z] = oldValue;
                undoLog.RemoveAt(i);
            }
        }


        //--------------------------------------------------------------------
        // 復元中の仮設置(マップキャッシュへの書き込み)
        //--------------------------------------------------------------------

        //タイルを仮設置する。ブロックID書き込み+坂の頭上ブロック+周囲への1/4占有フラグをまとめて行う
        //blockIdは0-31のタイルのほか、始点/終点では分岐ブロック(32-63)にもなる (原本のBICachePutRoad)
        public void PlaceTileInCache(Vector3Int pos, int blockId, int[,,] map, int depth, List<(int depth, Vector3Int pos, int oldValue)> undoLog)
        {
            WriteBlockId(pos, blockId, map, depth, undoLog);

            //上り・下り坂なら頭上セルに仮想ブロック(64-67)を置く
            if ((blockId >= 24) & (blockId < 32))
            {
                if (pos.y < SizeY - 1)
                {
                    if ((map[pos.x, pos.y + 1, pos.z] & BlockIdMask) == EmptyBlockId)
                        WriteBlockId(pos + new Vector3Int(0, 1, 0), SlopeHeadBlockId + blockId % 4, map, depth, undoLog);
                }
            }

            //斜め系なら周囲セルに1/4占有フラグを立てる
            int pattern = TileTable.CornerPatternOf[blockId];
            if ((pattern != 0) & (pattern <= 4))
                FillCornerNeighbors(pattern, pos, map, depth, undoLog);
            if (pattern == 5)
            {
                FillCornerNeighbors(1, pos, map, depth, undoLog);
                FillCornerNeighbors(4, pos, map, depth, undoLog);
            }
            if (pattern == 6)
            {
                FillCornerNeighbors(2, pos, map, depth, undoLog);
                FillCornerNeighbors(3, pos, map, depth, undoLog);
            }
        }

        //CornerPatterns[pattern-1]に従い、隣接2セルへ1/4占有フラグを立てる (原本のBINeighborhood)
        void FillCornerNeighbors(int pattern, Vector3Int pos, int[,,] map, int depth, List<(int depth, Vector3Int pos, int oldValue)> undoLog)
        {
            pattern--;
            var p1 = pos + new Vector3Int(TileTable.CornerPatterns[pattern, 0], 0, TileTable.CornerPatterns[pattern, 1]);
            SetCornerBits(p1, TileTable.CornerPatterns[pattern, 2], map, depth, undoLog);

            var p2 = pos + new Vector3Int(TileTable.CornerPatterns[pattern, 3], 0, TileTable.CornerPatterns[pattern, 4]);
            SetCornerBits(p2, TileTable.CornerPatterns[pattern, 5], map, depth, undoLog);
        }

        //セルのブロックID部分(bit0-9)だけを更新する (原本のBIdataWrite0_9)
        //※注意: 式は原本のまま。C#の優先順位では & より + が先に評価されるため
        //  「cell & (上位ビットマスク + blockId)」の意味になる。対象セルが空(下位10bit全部1)のときは
        //  意図どおり下位10bitがblockIdに置き換わる。原本と同一挙動を保つためあえて修正していない。
        public void WriteBlockId(Vector3Int pos, int blockId, int[,,] map, int depth, List<(int depth, Vector3Int pos, int oldValue)> undoLog)
        {
            int oldValue = map[pos.x, pos.y, pos.z];
            undoLog.Add((depth, pos, oldValue));
            map[pos.x, pos.y, pos.z] = map[pos.x, pos.y, pos.z] & 0b01111111111111111111110000000000 + blockId;
        }

        //セルの1/4占有フラグ(bit10-13)だけを立てる (原本のBIdataWrite10_13)
        public void SetCornerBits(Vector3Int pos, int cornerBit, int[,,] map, int depth, List<(int depth, Vector3Int pos, int oldValue)> undoLog)
        {
            if (pos.x < 0) return;
            if (pos.x >= SizeX) return;
            if (pos.z < 0) return;
            if (pos.z >= SizeZ) return;

            int oldValue = map[pos.x, pos.y, pos.z];
            undoLog.Add((depth, pos, oldValue));
            map[pos.x, pos.y, pos.z] |= (cornerBit & CornerMask);
        }


        //--------------------------------------------------------------------
        // 経路復元 本体
        //--------------------------------------------------------------------

        //Search()の結果から経路を1本取り出す (原本のRecover)
        //  goalPos/goalTile   : ゴール位置と進入方向(0-7)
        //  goalBlockId        : ゴールセルが実際に置き換わるブロックID(分岐接続なら32-63になり得る)
        //  startPos/startTile/startBlockId : 始点側の同上
        //戻り値: 終点→始点の順のPackState値リスト。経路がなければ空(または終点のみ)のリスト
        //呼び出し後、mapは必ず元の状態に戻っている
        public List<int> RecoverPath(Vector3Int goalPos, int goalTile, int goalBlockId, Vector3Int startPos_, int startTile, int startBlockId_, int[,,] map)
        {
            int gx = goalPos.x, gy = goalPos.y, gz = goalPos.z;
            path = new List<int>();
            if ((gx < 0) | (goalTile < 0)) return path;//あり得ない指定
            if (astar.bestCost[gx, gy, gz, goalTile] == Unreached) return path;//探索がゴールに到達していない
            if (goalPos == startPos_) return path;

            //仮設置のundoログ: (どの深さの操作か, セル座標, 元の値)
            var undoLog = new List<(int depth, Vector3Int pos, int oldValue)>();
            //始点と終点のブロックを先に仮設置する(端点はゲーム側で置けることが保証されている前提のため設置判定なし)
            PlaceTileInCache(startPos_, startTile, map, -1, undoLog);
            PlaceTileInCache(goalPos, goalBlockId, map, 0, undoLog);

            path.Add(astar.PackState(gx, gy, gz, goalBlockId));//0番目=終点タイル
            int totalCost = astar.bestCost[gx, gy, gz, goalTile];

            startPos = startPos_;
            startBlockId = startBlockId_;
            pathCompleted = false;
            backtrackSteps = 0; backtrackAborted = false;
            Backtrack(0, gx, gy, gz, goalTile, totalCost, map, undoLog);
            //ここでpathCompletedなら経路がpathに入っている。だめなら終点のみ(または空)

            //マップを原状復帰
            for (int i = undoLog.Count - 1; i >= 0; i--)
            {
                var (_, pos, oldValue) = undoLog[i];
                map[pos.x, pos.y, pos.z] = oldValue;
            }

            //※修正: バックトラックがステップ上限で打ち切られた場合は経路なし扱い(マップは上で全復元済み)
            if (backtrackAborted) path = new List<int>();

            return path;
        }


        //pathの各要素を(x, y, z, タイル種)に展開するユーティリティ (原本のKeiroToCells相当)
        public List<(int x, int y, int z, int tile)> DecodePath(List<int> path)
        {
            var cells = new List<(int x, int y, int z, int tile)>();
            for (int i = 0; i < path.Count; i++)
            {
                var (x, y, z, tile) = astar.UnpackState(path[i]);
                cells.Add((x, y, z, tile));
            }
            return cells;
        }
    }
}
