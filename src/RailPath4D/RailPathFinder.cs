using System.Collections.Generic;

//探索(RailAStar)と復元(PathRecovery)をまとめた入口クラス。
//原本ゲームの呼び出し手順(DjkMemInit → dk → Recover)をそのままの順序で1関数にしたもの。
//RailAStar/PathRecoveryを直接使ってもよい(その場合も同じ順序・同一インスタンスの使い回しで呼ぶこと)。
namespace RailPath4D
{
    public class RailPathFinder
    {
        public readonly RailAStar search;
        public readonly PathRecovery recovery;

        public RailPathFinder()
        {
            search = new RailAStar();
            recovery = new PathRecovery(search);
        }

        //経路探索+経路復元を一括実行する。
        //戻り値: 終点→始点の順で、PackStateで圧縮された(x,y,z,タイル種)のリスト。
        //        経路が見つからない場合は空 or 終点のみのリストが返る(Count >= 2 が成功判定)。
        //座標はマップのローカル座標(探索可能なのはx,zの外周1マスを除いた範囲)。
        //startTile/goalTile: 始点/終点の線路の向き(直線・斜めのタイルID 0～7)
        //startBlockId/goalBlockId: 始点/終点が実際に置き換わるブロックID(既設への分岐接続を含め0～63)
        public List<int> FindPath(
            Vector3Int startPos, int startTile, int startBlockId,
            Vector3Int goalPos, int goalTile, int goalBlockId,
            int[,,] map)
        {
            search.ResetForNextSearch();
            search.Search(startPos.x, startPos.y, startPos.z,
                          goalPos.x, goalPos.y, goalPos.z,
                          startTile, goalTile, map);
            return recovery.RecoverPath(goalPos, goalTile, goalBlockId,
                                        startPos, startTile, startBlockId, map);
        }

        //FindPathの戻り値を(x, y, z, タイル種)に展開
        public List<(int x, int y, int z, int tile)> Decode(List<int> path)
        {
            return recovery.DecodePath(path);
        }

        //空マップ(全セルEmptyBlockId)を生成するユーティリティ
        public static int[,,] CreateEmptyMap()
        {
            var map = new int[RailConst.SizeX, RailConst.SizeY, RailConst.SizeZ];
            for (int x = 0; x < RailConst.SizeX; x++)
                for (int y = 0; y < RailConst.SizeY; y++)
                    for (int z = 0; z < RailConst.SizeZ; z++)
                        map[x, y, z] = RailConst.EmptyBlockId;
            return map;
        }
    }
}
