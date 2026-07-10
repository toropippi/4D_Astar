using System.Collections.Generic;

//移植で追加した薄いファサード。
//原本の SelectingBox_RoadSetHeavyMethod が行っていた呼び出し手順
//   HeavyMethods():   djk.DjkMemInit() → djk.dk(start, end, ...)
//   ViewKeiro1frame(): dJKSetRoad.Recover(end..., start..., cacheBIdata)
//をそのままの順序で1関数にまとめただけで、探索・復元ロジック自体には一切手を入れていない。
//Djk/DJKSetRoadを直接使ってもよい(原本と同じ使い方)。
namespace RailPath4D
{
    public class RailPathFinder
    {
        public readonly Djk djk;
        public readonly DJKSetRoad djkSetRoad;

        public RailPathFinder()
        {
            djk = new Djk();
            djkSetRoad = new DJKSetRoad(djk);
        }

        //経路探索+経路復元を一括実行する。
        //戻り値: keiro。終点→始点の順で、exchange4Dto1Dで圧縮された(x,y,z,roadType)のリスト。
        //        経路が見つからない場合は空 or 終点のみのリストが返る(原本Recoverと同じ仕様)。
        //座標は cacheBIdata のローカル座標(0～WX-1等。探索可能なのは外周1マスを除いた範囲)。
        //startvecID/endvecID: 始点/終点の道路の向き(直線・斜めブロックID 0～7)
        //startBlockID/endBlockID: 始点/終点が実際に置き換わるブロックID(分岐含め0～63)
        public List<int> FindPath(
            Vector3Int startV3_Local, int startvecID, int startBlockID,
            Vector3Int endV3_Local, int endvecID, int endBlockID,
            int[,,] cacheBIdata)
        {
            djk.DjkMemInit();
            djk.dk(startV3_Local.x, startV3_Local.y, startV3_Local.z,
                   endV3_Local.x, endV3_Local.y, endV3_Local.z,
                   startvecID, endvecID, cacheBIdata);
            return djkSetRoad.Recover(endV3_Local, endvecID, endBlockID,
                                      startV3_Local, startvecID, startBlockID, cacheBIdata);
        }

        //keiroを(x,y,z,roadType)に展開
        public List<(int x, int y, int z, int roadType)> Decode(List<int> keiro)
        {
            return djkSetRoad.KeiroToCells(keiro);
        }

        //空マップ(全セルEMPTY_BLOCKID)を生成するユーティリティ
        public static int[,,] CreateEmptyMap()
        {
            var map = new int[CONST.CO.WX, CONST.CO.WY, CONST.CO.WZ];
            for (int x = 0; x < CONST.CO.WX; x++)
                for (int y = 0; y < CONST.CO.WY; y++)
                    for (int z = 0; z < CONST.CO.WZ; z++)
                        map[x, y, z] = CONST.CO.EMPTY_BLOCKID;
            return map;
        }
    }
}
