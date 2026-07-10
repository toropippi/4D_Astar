using System.Collections;
using System.Collections.Generic;
using System;
using System.Threading;

//移植元: ParamegaFactory Assets/Scripts/Road/Djk.cs
//忠実移植。変更点は以下のみ:
//  ・UnityEngine 依存の除去 (MonoBehaviour継承をやめ、Vector2IntをRailPath4D.Vector2Intに置換)
//  ・Unityの Start() をコンストラクタに変更 (処理内容は同一)
//  ・tokenSource をコンストラクタで初期化 (原本はUnity側の呼び出し元が実行前に代入する。
//    未代入のままdk()を呼ぶとNullReferenceExceptionになるため既定値を入れただけで、
//    外部から差し替えて使う運用は原本と同じ)
//テーブル・ビット演算・アルゴリズムは一切変更していない。

//100*100*100くらいのサイズの3Dのマップ情報を保持し、
//そのデータをもとにダイクストラを行う関数群をもつobject
//道路のinstanceは別
//ダイクストラと言いつつA*に改変している

namespace RailPath4D
{
    public class Djk
    {
        //自分がroad_type=iのときnxtList[nxtListList[i]]が接続先になりうる
        int[] nxtListList = new int[] { 0, 4, 6, 2, 7, 3, 1, 5, 7, 4, 1, 4, 0, 3, 0, 5, 7, 2, 5, 2, 3, 6, 1, 6, 6, 2, 0, 4, 2, 6, 4, 0 };
        int[,] nxtList = new int[8, 5] {
            { 0,8,10,26,31 },
            { 6,14,19,-1,-1 },
            { 3,20,22,25,28 },
            { 5,9,17,-1,-1 },
            { 1,13,15,27,30 },
            { 7,11,23,-1,-1 },
            { 2,16,18,24,29 },
            { 4,12,21,-1,-1 }
        };

        //基本的に今いるマスから次のマスに移動するとき、次に選ぶマスの種類によってnextposが決まる。
        //ただし今いるマスが24,25,26,27の時は例外
        //4次元目は距離、距離はマス内の経路の距離になっている(現時点のマスの中心から次のマスの中心でないことに注意)
        int[,] dxyz = new int[,] {
            { 0 ,0,1 ,10},
            { 0 ,0,-1,10},
            { 1 ,0,0 ,10},
            { -1,0,0 ,10},//3

            { 1 ,0,1 ,14},
            { -1,0,-1,14},
            { -1,0,1 ,14},
            { 1 ,0,-1,14},//7

            { 0 ,0,1 ,12},
            { -1,0,-1,12},
            { 0 ,0,1 ,12},
            { 1 ,0,-1,12},//11

            { 1 ,0,1 ,12},
            { 0 ,0,-1,12},
            { -1,0,1 ,12},
            { 0 ,0,-1,12},//15

            { 1 ,0,0 ,12},
            { -1,0,-1,12},
            { 1 ,0,0 ,12},
            { -1,0,1 ,12},//19

            { -1,0,0 ,12},
            { 1 ,0,1 ,12},
            { -1,0,0 ,12},
            { 1 ,0,-1,12},//23

            { 1 ,0,0 ,11},
            { -1,0,0 ,11},
            { 0 ,0,1 ,11},
            { 0 ,0,-1,11},//27

            { -1,-1,0 ,11},
            { 1 ,-1,0 ,11},
            { 0 ,-1,-1,11},
            { 0 ,-1,1 ,11},//31
        };



        //ダイクストラ用
        public int __addcnt;//デバッグ用
        public int[,,,] ddmy = new int[CONST.CO.WX, CONST.CO.WY, CONST.CO.WZ, CONST.CO.DJKW]; //4次元配列。暫定最短距離が入る
        List<int> ddmy_valslist = new List<int>();//数値置換メモ。初期化高速用

        const int LISTNUM = 2048;
        List<Vector2Int>[] djklist = new List<Vector2Int>[LISTNUM];
        int[] listactv = new int[LISTNUM];
        int listactv_min;//listactvに0以外の数字が初めて出てくる位置

        //task周り
        public CancellationTokenSource tokenSource;


        public Djk()
        {
            tokenSource = new CancellationTokenSource();

            for (int i = 0; i < LISTNUM; i++)
                djklist[i] = new List<Vector2Int>();

            for (int i = 0; i < CONST.CO.WX; i++)
            {
                for (int j = 0; j < CONST.CO.WY; j++)
                {
                    for (int k = 0; k < CONST.CO.WZ; k++)
                    {
                        for (int l = 0; l < CONST.CO.DJKW; l++)
                        {
                            ddmy[i, j, k, l] = 999999999;
                        }
                    }
                }
            }
        }

        //ダイクストラ用の初期化、これはdk関数と同じく、カーソル(注目マス)が移動するごとに呼び出される。
        //この関数を実行している最中にタスクキャンセルされることはない
        public void DjkMemInit()
        {
            __addcnt = 0;
            //var time1 = DateTime.Now.Second * 1000 + DateTime.Now.Millisecond;
            for (int i = 0; i < ddmy_valslist.Count; i++)
            {
                var (tx, ty, tz, p4) = exchange1Dto4D(ddmy_valslist[i]);
                ddmy[tx, ty, tz, p4] = 999999999;
            }

            ddmy_valslist.Clear();

            for (int i = 0; i < LISTNUM; i++)
            {
                if (listactv[i] != 0)
                {
                    djklist[i].Clear();
                }
                listactv[i] = 0;
            }
            //var time2 = DateTime.Now.Second * 1000 + DateTime.Now.Millisecond- time1;
            //Debug.Log(time2);
        }

        //rangeの判定だけ
        public bool chkrange(int inx, int iny, int inz)
        {
            int flag = 0;
            if ((inx >= 1) & (inx < CONST.CO.WX - 1)) flag++;
            if ((iny >= 0) & (iny < CONST.CO.WY)) flag++;
            if ((inz >= 1) & (inz < CONST.CO.WZ - 1)) flag++;
            return (flag == 3);
        }

        //sx,sy,sz,road_typeの情報を1つのintに格納
        public int exchange4Dto1D(int inx, int iny, int inz, int road_type)
        {
            int flag;
            flag = inx + iny * CONST.CO.WX + inz * CONST.CO.WX * CONST.CO.WY + CONST.CO.WX * CONST.CO.WY * CONST.CO.WZ * road_type;
            return flag;
        }

        //sx,sy,sz,road_typeの情報を1つのintに格納
        public (int, int, int, int) exchange1Dto4D(int i4)
        {
            int x, y, z, road_type;
            road_type = i4 / (CONST.CO.WX * CONST.CO.WY * CONST.CO.WZ);
            i4 %= (CONST.CO.WX * CONST.CO.WY * CONST.CO.WZ);
            z = i4 / (CONST.CO.WX * CONST.CO.WY);
            i4 %= (CONST.CO.WX * CONST.CO.WY);
            y = i4 / CONST.CO.WX;
            i4 %= CONST.CO.WX;
            x = i4;
            return (x, y, z, road_type);
        }

        //設置できるか判定、出口が斜めでない場合、かつ坂道でない場合
        bool SetRoadCheckMain0(int nextx, int nexty, int nextz, int[,,] cacheBIdata)
        {
            int nextcell = cacheBIdata[nextx, nexty, nextz];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            return ((nextcell & 0b00000000000000000000001111111111) == CONST.CO.EMPTY_BLOCKID);//空なら、斜め埋めブロックあるなしにかかわらずOK
        }

        //設置できるか判定、出口が斜め右上の場合
        bool SetRoadCheckMain1(int nextx, int nexty, int nextz, int[,,] cacheBIdata)
        {
            int nextcell = cacheBIdata[nextx, nexty, nextz];

            //空かつ斜め埋め1024以外じゃないと置けない
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            if ((nextcell & 0b00000000000000000000011111111111) != CONST.CO.EMPTY_BLOCKID) return false;

            //かつ
            nextcell = cacheBIdata[nextx + 1, nexty, nextz];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 24) return false;
            if (nextcell == 27) return false;
            if (nextcell == 28) return false;
            if (nextcell == 31) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }

            //かつ
            nextcell = cacheBIdata[nextx, nexty, nextz + 1];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 25) return false;
            if (nextcell == 26) return false;
            if (nextcell == 29) return false;
            if (nextcell == 30) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }

            return true;
        }


        //設置できるか判定、出口が斜め左上の場合
        bool SetRoadCheckMain2(int nextx, int nexty, int nextz, int[,,] cacheBIdata)
        {
            int nextcell = cacheBIdata[nextx, nexty, nextz];

            //空かつ斜め埋め2048以外じゃないと置けない
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            if ((nextcell & 0b00000000000000000000101111111111) != CONST.CO.EMPTY_BLOCKID) return false;

            //かつ
            nextcell = cacheBIdata[nextx - 1, nexty, nextz];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 25) return false;
            if (nextcell == 27) return false;
            if (nextcell == 29) return false;
            if (nextcell == 31) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }

            //かつ
            nextcell = cacheBIdata[nextx, nexty, nextz + 1];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 24) return false;
            if (nextcell == 26) return false;
            if (nextcell == 28) return false;
            if (nextcell == 30) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }

            return true;
        }


        //設置できるか判定、出口が斜め左下の場合
        bool SetRoadCheckMain3(int nextx, int nexty, int nextz, int[,,] cacheBIdata)
        {
            int nextcell = cacheBIdata[nextx, nexty, nextz];
            //空かつ斜め埋め4096以外じゃないと置けない
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            if ((nextcell & 0b00000000000000000001001111111111) != CONST.CO.EMPTY_BLOCKID) return false;

            //かつ
            nextcell = cacheBIdata[nextx - 1, nexty, nextz];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 25) return false;
            if (nextcell == 26) return false;
            if (nextcell == 29) return false;
            if (nextcell == 30) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }
            //かつ
            nextcell = cacheBIdata[nextx, nexty, nextz - 1];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 24) return false;
            if (nextcell == 27) return false;
            if (nextcell == 28) return false;
            if (nextcell == 31) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }

            return true;
        }



        //設置できるか判定、出口が斜め右下の場合
        bool SetRoadCheckMain4(int nextx, int nexty, int nextz, int[,,] cacheBIdata)
        {
            int nextcell = cacheBIdata[nextx, nexty, nextz];
            //空かつ斜め埋め8192以外じゃないと置けない
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            if ((nextcell & 0b00000000000000000010001111111111) != CONST.CO.EMPTY_BLOCKID) return false;

            //かつ
            nextcell = cacheBIdata[nextx + 1, nexty, nextz];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 24) return false;
            if (nextcell == 26) return false;
            if (nextcell == 28) return false;
            if (nextcell == 30) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }
            //かつ
            nextcell = cacheBIdata[nextx, nexty, nextz - 1];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000000001111111111;//色情報落とす
            if (nextcell == 25) return false;
            if (nextcell == 27) return false;
            if (nextcell == 29) return false;
            if (nextcell == 31) return false;
            if (nextcell >= 64)
            {
                if (nextcell < 68) return false;
            }

            return true;
        }



        //設置できるか判定、坂道の場合
        bool SetRoadCheckMain5(int nextx, int nexty, int nextz, int road_type, int[,,] cacheBIdata)
        {
            int iflag = 0;
            int tid = (road_type - 24) % 4;
            tid = (tid / 2) + (tid % 2) * 2 + 3;
            int cellid0 = (1 << (tid % 4 + 10)) + CONST.CO.EMPTY_BLOCKID;
            int cellid1 = (1 << ((tid + 1) % 4 + 10)) + CONST.CO.EMPTY_BLOCKID;
            int road_type4 = road_type % 4;

            int nextcell = cacheBIdata[nextx, nexty, nextz];
            if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
            nextcell &= 0b00000000000000000011111111111111;//色情報落とす
            //条件満たしてればok
            if ((nextcell == CONST.CO.EMPTY_BLOCKID) |
                (nextcell == cellid0) | (nextcell == cellid1) |
                (nextcell == 64 + road_type4)) iflag = 1;

            //かつ
            if (nexty < CONST.CO.WY - 1)//最上位レイヤーでなければ
            {
                nextcell = cacheBIdata[nextx, nexty + 1, nextz];
                if (nextcell >= CONST.CO.BUILDINGS_BLOCKID) return false;//ビルならダメ
                nextcell &= 0b00000000000000000000001111111111;//色情報落とす
                if ((nextcell == CONST.CO.EMPTY_BLOCKID)
                | (nextcell == 24 + road_type4)
                | (nextcell == 28 + road_type4)) iflag++;
            }
            else //最上位レイヤーならOK
            {
                iflag++;
            }
            return (iflag == 2);
        }












        //置けるか判定する関数
        //range判定を必ず前にしておかないといけない
        //一応距離判定も前にする前提
        public bool ChkSetting(int nextx, int nexty, int nextz, int road_type, int[,,] cacheBIdata)
        {
            //置けるか判定(一番重要)
            bool flag = true;
            switch (road_type)
            {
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
                    flag = SetRoadCheckMain0(nextx, nexty, nextz, cacheBIdata);
                    break;
                case 4:
                case 8:
                case 16:
                    flag = SetRoadCheckMain1(nextx, nexty, nextz, cacheBIdata);
                    break;
                case 6:
                case 10:
                case 22:
                    flag = SetRoadCheckMain2(nextx, nexty, nextz, cacheBIdata);
                    break;
                case 5:
                case 13:
                case 20:
                    flag = SetRoadCheckMain3(nextx, nexty, nextz, cacheBIdata);
                    break;
                case 7:
                case 15:
                case 18:
                    flag = SetRoadCheckMain4(nextx, nexty, nextz, cacheBIdata);
                    break;
                case 24:
                case 25:
                case 26:
                case 27:
                case 28:
                case 29:
                case 30:
                case 31:
                    flag = SetRoadCheckMain5(nextx, nexty, nextz, road_type, cacheBIdata);
                    break;
                default:
                    flag = false;
                    break;
            }

            return flag;

        }



        //推定距離、この場合最短の可能性を挙げるとより良い
        int Aastarisk_heuristics(int tx, int ty, int tz, int ex, int ey, int ez)
        {
            int ansleng = 0;

            int xx = tx > ex ? tx - ex : ex - tx;
            int yy = ty > ey ? ty - ey : ey - ty;
            int zz = tz > ez ? tz - ez : ez - tz;

            int sxz;
            if (xx < zz)
            {
                sxz = zz - xx;
                zz = xx;
            }
            else
            {
                sxz = xx - zz;
                xx = zz;
            }

            if (yy <= sxz)
            {
                ansleng += 11 * yy;
                sxz -= yy;
                ansleng += 10 * sxz;
                ansleng += 12 * xx;
            }
            else
            {
                ansleng += 11 * sxz;
                yy -= sxz;
                if (yy <= (xx + zz))
                {
                    ansleng += 11 * yy;
                    ansleng += 12 * (xx + zz - yy) / 2;
                }
                else
                {
                    ansleng += 11 * yy;
                }
            }

            return ansleng;
        }




        //ダイクストラ実行。初期かは別。経路復元も別
        //cacheBIdataのところは参照渡し
        public void dk(int sx, int sy, int sz, int ex, int ey, int ez, int startvecID, int endvecID, int[,,] cacheBIdata)
        {
            bool EqualendvecID(int txdx, int tydy, int tzdz, int next_rtype)
            {
                if (ex != txdx) return false;
                if (ey != tydy) return false;
                if (ez != tzdz) return false;
                if (endvecID != next_rtype) return false;
                return true;
            }

            int startleng = Aastarisk_heuristics(sx, sy, sz, ex, ey, ez);
            //出発地点のタイルを登録
            djklist[startleng].Add(new Vector2Int(0, exchange4Dto1D(sx, sy, sz, startvecID)));
            ddmy[sx, sy, sz, startvecID] = 0;
            //kmem[sx, sy, sz, startvecID] = -999999999;
            ddmy_valslist.Add(exchange4Dto1D(sx, sy, sz, startvecID));

            //出発地点を登録
            listactv[startleng] = 1;
            listactv_min = startleng;

            //もし出発点と終了地点が同じなら
            if ((sx == ex) & (sy == ey) & (sz == ez) & (startvecID == endvecID))
            {
                return;
            }

            int bflag = 0;
            for (int iii = 0; ;)
            {
                for (; listactv_min < LISTNUM; listactv_min++)//ここの計算量はたかだか270ループ/経路探索くらい
                {
                    if (listactv[listactv_min] != 0) break;
                }
                iii = listactv_min;
                if (iii == LISTNUM) break;

                for (int jjj = 0; jjj < djklist[iii].Count; jjj++)//最大83～270万ループ
                {
                    Vector2Int nowpos_v2 = djklist[iii][jjj];
                    int nowlength = nowpos_v2.x;
                    int nowpos = nowpos_v2.y;
                    int tx, ty, tz, road_type;
                    (tx, ty, tz, road_type) = exchange1Dto4D(nowpos);

                    //if (EqualendvecID(tx, ty, tz, road_type)){ bflag = 1; break; }//キューにいれるときに判定しているのでいらない

                    //今の自分の位置から前後左右斜め上下どこにいけるか
                    int next_rtype;
                    for (int i = 0; i < 5; i++)
                    {
                        next_rtype = nxtList[nxtListList[road_type], i];
                        if (next_rtype == -1) break;

                        int dx, dy = 0, dz;
                        if ((road_type >= 24) & (road_type < 28)) dy++;
                        dx = dxyz[next_rtype, 0];
                        dy += dxyz[next_rtype, 1];
                        dz = dxyz[next_rtype, 2];
                        int glen = dxyz[next_rtype, 3];//次のタイルまでの長さ
                        int next_len = nowlength + glen;
                        int tdx = tx + dx;//まとめたほうがコードもみやすい多分速度も速い？
                        int tdy = ty + dy;//まとめたほうがコードもみやすい
                        int tdz = tz + dz;//まとめたほうがコードもみやすい

                        if (chkrange(tdx, tdy, tdz) == false) continue;//範囲外
                        if (ddmy[tdx, tdy, tdz, next_rtype] <= next_len) continue;//すでに短いのがある

                        //もし次に追加しようとするnodeがゴールそのものだったら即決定。これは最後の道が決めうちなので
                        //最後の道-1までの経路長+最後の道の長さ=全体での経路長になるから、いまのdjklist[iii]内にない(いまよりもっと長い経路)から
                        //最後の道に最短でつながることは絶対にない
                        if (EqualendvecID(tdx, tdy, tdz, next_rtype))
                        {
                            ddmy[tdx, tdy, tdz, next_rtype] = next_len;
                            ddmy_valslist.Add(exchange4Dto1D(tdx, tdy, tdz, next_rtype));
                            bflag = 1;
                            break;
                        }

                        //que追加フェーズ,//ChkSetting = 置けるか判定する関数
                        //※原作からの修正: 復元DFS(DJKSetRoad)と同じ「順方向+逆方向」の設置判定にする(坂24以上は原作どおり順方向のみ)。
                        //  原作は順方向のみで復元側より判定が甘く、「dkは最短距離を確定するのに復元が全パターン弾かれて
                        //  経路なしになる」ケースがあった(例: 斜め入りカーブt12の角占有ビット競合)。
                        //  この修正でdkが確定する距離=実際に敷ける経路の距離になり、復元のバックトラックもほぼ消える。
                        if (ChkSetting(tdx, tdy, tdz, next_rtype, cacheBIdata)
                            && ((next_rtype >= 24) || ChkSetting(tdx, tdy, tdz, next_rtype ^ 1, cacheBIdata)))
                        {
                            ddmy[tdx, tdy, tdz, next_rtype] = next_len;
                            ddmy_valslist.Add(exchange4Dto1D(tdx, tdy, tdz, next_rtype));
                            int hlen = Aastarisk_heuristics(tdx, tdy, tdz, ex, ey, ez);
                            if (hlen + next_len >= LISTNUM) continue;//経路が長すぎてスタックオーバー
                            djklist[hlen + next_len].Add(new Vector2Int(next_len, exchange4Dto1D(tdx, tdy, tdz, next_rtype)));
                            __addcnt++;
                            if (hlen + next_len < listactv_min) listactv_min = hlen + next_len;
                            listactv[hlen + next_len] = 1;
                        }
                    }//上下左右追加終わり
                    if (bflag == 1) break;
                }//階層ループ終わり

                if (bflag == 1) break;
                djklist[iii].Clear();
                listactv[iii] = 0;
                if (tokenSource.Token.IsCancellationRequested) break;//強制終了
            }//ダイクストラループ終わり

            //Debug.Log(__addcnt);//デバッグ用
            return;
        }//関数の終了




    }
}
/*
 * TODO
 * ddmy = new int[CONST.CO.WX, CONST.CO.WY, CONST.CO.WZ, CONST.CO.DJKW]; //4次元配列。距離が入る
 * の4次元目のところは32パターン→8パターンに減らせるはず
 *
 * EqualendvecIDはメモリアクセスにすることでO(1)でできるがメモリがたくさん必要、いまでも十分か
 */

/*
 * 実装方法についての考察
 * 1:終点位置またはベクトルが変わったら毎度最短経路を検索する方式
 * 2:一度計算した経路の最短距離を保存しておく方式
 *
 * 一見1のほうが効率が悪そうだが、2は結局、まだ最短距離がわからない地点までの最短経路を求めるのにA*を計算する必要があり
 * そのためにはddmyを使い回すことはできない。なぜなら計算途中で求めた最短距離をddmyに上書きする方式を良しとすると、
 * 一度訪れた場所に格納されている最短距離が、過去に求めた最短距離か今求めた最短距離かわからない。すると今求めた最短距離でも再度キューに
 * 入れてしまうことになり明らかに1より計算量が多くなってしまう。かといってddmyより短いものだけをキューにいれる方針とするとすぐにキューが殻になってしまう。
 * これを回避するには過去に求めたddmyを別変数として保存しておく必要があるが、それをするくらいなら1の方式をとったほうがコードが簡単だし可読性も高い。
 * つまり、2の方式をとるメリットは、一度訪れた場所の最短距離は再度計算しなくて済む、ということになる。デメリットはまだ訪れてない場所を計算するために過去のddmyを別に保存するために、今計算した新たに求まった最短距離の情報を過去用のddmyに追加保存するという余分な計算がはいり、さらに可読性が下がる、ということになる。
 * よって1の方式をとっている。
 * */
