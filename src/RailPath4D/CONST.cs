//移植元: ParamegaFactory Assets/Scripts/CONSTfunc/CONST.cs
//Djk / DJKSetRoad が参照する定数のみを忠実に抜き出したもの。値は原本と同一。
//namespace を RailPath4D.CONST にすることで、移植元コードの CONST.CO.XXX という参照記法をそのまま維持している。

namespace RailPath4D.CONST
{
    public static class CO
    {
        public const int BPC = 16;//block per chank。1チャンクあたりのx,zの長さ。x,z共通
        public const int CACHECSZ = 5;//cacheBIdataのchankの大きさ、デフォルトで5*5chank x,z共通。奇数である必要がある

        public const int WX = CACHECSZ * BPC;
        public const int WY = 32;
        public const int WZ = CACHECSZ * BPC;

        //道路敷くときの
        //ダイクストラ計算の4次元目。情報量
        public const int DJKW = 32;

        //ブロックID関連
        public const int EMPTY_BLOCKID = 1023;//空ブロック
        public const int BUILDINGS_BLOCKID = 1 << 18;//ビルIDの境目

        public const int ROADID_NUM = 68;//道路の種類数68
    }
}
