//マップサイズとセル値エンコーディングの定義。
//
//マップは int[SizeX, SizeY, SizeZ] の3次元配列で、各セル(int)のビットレイアウトは:
//  bit 0-9   : ブロックID (0～67=線路タイル, 1023=空きセル)
//  bit 10-13 : 斜め線路による1/4占有フラグ。セルの四隅のどこが使われているか
//              (CornerNE=+x+z角, CornerNW=-x+z角, CornerSW=-x-z角, CornerSE=+x-z角)
//  bit 14以降: 色などゲーム側の付加情報(経路探索では BlockIdMask/CornerMask でマスクして無視)
//  BuildingBlockIdStart(2^18)以上 : ビル。常に通行不可
//
//移植元: ParamegaFactory Assets/Scripts/CONSTfunc/CONST.cs (値はすべて原本と同一)

namespace RailPath4D
{
    public static class RailConst
    {
        //探索範囲のマップサイズ。原本では「5チャンク×16マス」= 80 のキャッシュ領域だった
        public const int SizeX = 80;
        public const int SizeY = 32;//高さ(レイヤー数)
        public const int SizeZ = 80;

        //タイル種類数 = 状態空間の第4次元の幅 (原本のDJKW)
        public const int TileTypeCount = 32;

        //--- セル値のビットレイアウト ---
        public const int BlockIdMask = 0b1111111111;      //bit0-9: ブロックID部分
        public const int EmptyBlockId = 1023;             //ブロックIDが1023なら空きセル (原本のEMPTY_BLOCKID)

        public const int CornerNE = 1 << 10;              //1024: +x+z角の1/4占有
        public const int CornerNW = 1 << 11;              //2048: -x+z角の1/4占有
        public const int CornerSW = 1 << 12;              //4096: -x-z角の1/4占有
        public const int CornerSE = 1 << 13;              //8192: +x-z角の1/4占有
        public const int CornerMask = CornerNE | CornerNW | CornerSW | CornerSE;

        public const int BuildingBlockIdStart = 1 << 18;  //これ以上の値はビル (原本のBUILDINGS_BLOCKID)

        //上り坂(タイル24-27)の頭上セルに自動で置かれる仮想ブロックID。64+坂の向き(0-3) = 64～67
        public const int SlopeHeadBlockId = 64;

        //--- コスト(セル内経路長) ---
        //整数コスト。斜め14≒直線10×√2。カーブ12と坂11はその中間の近似値
        public const int CostStraight = 10;
        public const int CostDiagonal = 14;
        public const int CostCurve = 12;//カーブ(直線⇔斜めの接続タイル)
        public const int CostSlope = 11;

        //--- 探索用 ---
        public const int Unreached = 999999999;           //bestCostの初期値(未到達)
    }
}
