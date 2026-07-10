using System.Collections;
using System.Collections.Generic;

//移植元: ParamegaFactory Assets/Scripts/Road/DJKSetRoad.cs
//忠実移植。変更点は以下のみ:
//  ・UnityEngine 依存の除去 (MonoBehaviour継承をやめ、Vector3IntをRailPath4D.Vector3Intに置換)
//  ・Unityの Awake() をコンストラクタに変更 (処理内容は同一。djkはGetComponentの代わりに引数で受け取る)
//  ・道路のGameObjectインスタンス化を担う KeiroToInstance_1frame / KeiroToInstance の2関数と、
//    そのためだけのフィールド(InstancePlane/MapData/Destroy1frameScript)を削除
//    (描画専用でパス計算には無関係。代わりにkeiroのデコードヘルパ KeiroToCells を追加)
//テーブル・ビット演算・DFS復元アルゴリズムは一切変更していない。

//ダイクストラの結果から復元＆道路設置を担当するコード
//そのうち復元をわけたい。あとdfsで経路選別も
namespace RailPath4D
{
    public class DJKSetRoad
    {
        Djk djk;

        List<int> keiro = new List<int>();

        //再帰関連
        List<int> rnd5List;
        Vector3Int STARTV3LOCAL;
        int STARTBLOCKID;
        bool bflag;//再帰から復帰するフラグ

        //※原作からの修正: DFSの暴走対策。
        //  同着最短経路が大量にあるマップでDFS復元が最悪指数時間になるため、ステップ数に上限を設ける。
        //  上限に達したら打ち切って「経路なし」扱いにする(原作は無制限=ハングし得る)。
        //  dk側の順+逆判定の修正によりバックトラック自体がほぼ発生しなくなったため、通常は到達しない保険。
        public int dfsStepLimit = 1000000;
        int dfsSteps;
        bool dfsAborted;

        //revList[i][j]は、iを入力するとj0～5に「iにつながる元の経路」が番号ではいっている
        int[,] revList = new int[32, 5] {
            {0,12,14,26,31},
            {1,9,11,27,30},
            {2,21,23,24,29},
            {3,17,19,25,28},
            {4,8,16,-1,-1},
            {5,13,20,-1,-1},
            {6,10,22,-1,-1},
            {7,15,18,-1,-1},
            {0,12,14,26,31},
            {5,13,20,-1,-1},
            {0,12,14,26,31},
            {7,15,18,-1,-1},
            {4,8,16,-1,-1},
            {1,9,11,27,30},
            {6,10,22,-1,-1},
            {1,9,11,27,30},
            {2,21,23,24,29},
            {5,13,20,-1,-1},
            {2,21,23,24,29},
            {6,10,22,-1,-1},
            {3,17,19,25,28},
            {4,8,16,-1,-1},
            {3,17,19,25,28},
            {7,15,18,-1,-1},
            {2,21,23,24,29},
            {3,17,19,25,28},
            {0,12,14,26,31},
            {1,9,11,27,30},
            {3,17,19,25,28},
            {2,21,23,24,29},
            {1,9,11,27,30},
            {0,12,14,26,31}
        };

        //基本的に今いるマスから次のマスに移動するとき、次に選ぶマスの種類によってnextposが決まる。
        //逆方向に経路復元するときは、今いるマスをみて、前のマスの位置を決める。
        //ただし接続元に24,25,26,27がある時は、このリストの座標からさらにyを1下げて検索する必要がある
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


        public DJKSetRoad(Djk djk)
        {
            this.djk = djk;
            rnd5List = new List<int>();
            int[] tmp = new int[5];

            for (int i = 0; i < 3125; i++)
            {
                for (int j = 0; j < 5; j++)
                    tmp[j] = 0;
                int ii = i;
                for (int j = 0; j < 5; j++)
                {
                    tmp[ii % 5]++;
                    ii /= 5;
                }
                int fg = 0;
                for (int j = 0; j < 5; j++)
                    if (tmp[j] == 1) fg++;
                if (fg == 5)
                {
                    rnd5List.Add(i);
                }
            }
        }



        //depi 深さ、ループ型でいうi
        void DFS(int depi, int ex, int ey, int ez, int pos4th, int backlen, int[,,] cacheBIdata, List<(int, Vector3Int, int)> history_cache)
        {
            //いらない
            //if (bflag == true) return;//経路確定または確定経路が0個

            //※原作からの修正: ステップ上限による打ち切り(keiroへの追加前に判定するので状態は壊れない。
            //  cacheの巻き戻しはRecover末尾の全復元ループが行う)
            if (dfsAborted) return;
            if (++dfsSteps > dfsStepLimit) { dfsAborted = true; return; }

            if (depi != 0)//終点はすでにいれてる
            {
                keiro.Add(djk.exchange4Dto1D(ex, ey, ez, pos4th));
                BICachePutRoad(new Vector3Int(ex, ey, ez), pos4th, cacheBIdata, depi, history_cache);
            }

            int nowlen = backlen;
            backlen = nowlen - dxyz[pos4th, 3];
            if (backlen == 0) //次が始点と確定→keiro確定
            {
                keiro.Add(djk.exchange4Dto1D(STARTV3LOCAL.x, STARTV3LOCAL.y, STARTV3LOCAL.z, STARTBLOCKID));
                bflag = true;//グローバル変数
                return;
            }
            Vector3Int bckpos = new Vector3Int(ex - dxyz[pos4th, 0], ey - dxyz[pos4th, 1], ez - dxyz[pos4th, 2]);//今の道路の種類で前の座標が1意に決まる

            int rnd = 2930;// rnd5List[Random.Range(0, 120)];
            for (int jj = 0; jj < 5; jj++)
            {
                int j = rnd % 5;
                rnd /= 5;
                var r = revList[pos4th, j];
                if (r == -1) continue;
                int downflg = 0;
                if ((r >= 24) & (r < 28))//接続元が24-27のとき、つまり上り坂ならyを1下げて考える
                {
                    if (bckpos.y == 0) continue;
                    downflg = 1;
                }
                if (djk.ddmy[bckpos.x, bckpos.y - downflg, bckpos.z, r] != backlen) continue;//if == なら正しそうな経路、ただし設置判定はまだ
                //設置判定。坂道じゃない、つまり24未満なら逆方向も考える
                bool setflag;
                if (r < 24)
                {
                    setflag = djk.ChkSetting(bckpos.x, bckpos.y, bckpos.z, r, cacheBIdata) && djk.ChkSetting(bckpos.x, bckpos.y, bckpos.z, r ^ 1, cacheBIdata);
                }
                else //坂道なら1通りを考える
                {
                    setflag = djk.ChkSetting(bckpos.x, bckpos.y - downflg, bckpos.z, r, cacheBIdata);
                }

                if (setflag)//設置判定でokなら、まだこの先で詰まる可能性があるので全パターン調べたい
                {
                    DFS(depi + 1, bckpos.x, bckpos.y - downflg, bckpos.z, r,
                        backlen, cacheBIdata, history_cache);
                    if (bflag == true) return;//経路確定
                }
            }

            //ここにきている時点でbflagはfalse
            //5パターン全部調べても良い経路がなかった→前の再帰に戻りそこから再検索したい。
            //そのためにはこの再帰内でBICachePutRoadにいれた変更を戻さないといけない
            //if (depi == 0) return;//終点はすでにいれてる→終点も削除して終了のパターンなら、必ずDFS初期呼び出し行に戻るのでこれでヨシ
            //経路を1マス消す＝keiro[depi]をけす
            keiro.RemoveAt(depi);
            for (int iii = history_cache.Count - 1; iii >= 0; iii--)
            {
                int idx, v;
                Vector3Int v3i;
                (idx, v3i, v) = history_cache[iii];
                if (idx != depi) break;//以降idx==depiなのでやりもどしていく
                cacheBIdata[v3i.x, v3i.y, v3i.z] = v;
                history_cache.RemoveAt(iii);
            }
            return;
        }







        /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //ここからは経路復元の時点で設置できるか判定するためのキャッシュBI専用　SetRoad
        /// <param name="putpos">ローカル座標</param>
        /// <param name="roadid">道路id 0～31</param>例外的に分岐するやつも最初と最後にあるので実質0～63
        /// //cacheBIdataはHeavyMethodで実体化したのをポインタわたし
        public void BICachePutRoad(Vector3Int putpos, int roadid, int[,,] cacheBIdata, int listi, List<(int, Vector3Int, int)> ls)
        {
            //putposは必ずddmyのrange範囲内
            // BIは上書き厳禁。指定BITのみの更新をする
            BIdataWrite0_9(putpos, roadid, cacheBIdata, listi, ls);

            //次に周囲のBIのこと
            if ((roadid >= 24) & (roadid < 32)) //y方向に斜めの道路
            {
                if (putpos.y < CONST.CO.WY - 1)
                {
                    if ((cacheBIdata[putpos.x, putpos.y + 1, putpos.z] & 1023) == CONST.CO.EMPTY_BLOCKID)
                        BIdataWrite0_9(putpos + new Vector3Int(0, 1, 0), 64 + roadid % 4, cacheBIdata, listi, ls);
                }
            }

            //斜め占拠マスBI設定
            int xid = neighborhoodFillListList[roadid];
            if ((xid != 0) & (xid <= 4))
                BINeighborhood(xid, putpos, cacheBIdata, listi, ls);
            if (xid == 5)
            {
                BINeighborhood(1, putpos, cacheBIdata, listi, ls);
                BINeighborhood(4, putpos, cacheBIdata, listi, ls);
            }
            if (xid == 6)
            {
                BINeighborhood(2, putpos, cacheBIdata, listi, ls);
                BINeighborhood(3, putpos, cacheBIdata, listi, ls);
            }
        }



        //ある道路を設置するときにそれが斜めの場合
        //周囲4マスに占領マスが出現する
        //道路タイプがiのとき
        //xid=neighborhoodFillListList[i]として
        //xidが1～4のときneighborhoodList[xid-1]に従ってマスが埋まる
        //xidが5のときxid=1とxid=4をやる
        //xidが6のときxid=2とxid=3をやる
        int[] neighborhoodFillListList = new int[] {
            0,0,0,0,
            5,5,6,6,
            1,1,2,2,
            4,4,3,3,
            1,1,3,3,
            4,4,2,2,
            0,0,0,0,
            0,0,0,0,
            1,2,4,3,
            1,2,4,3,
            5,5,5,5,
            6,6,6,6,
            1,2,4,3,
            1,2,4,3,
            5,5,5,5,
            6,6,6,6
        };

        //x,z,占拠マスid(=ブロックID),x,z,占拠マスid(=ブロックID)
        int[,] neighborhoodList = new int[,] {
            { 1,0,2048,0,1,8192 },//0 A
            { -1,0,1024,0,1,4096 },//1 B
            { 1,0,4096,0,-1,1024 },//2 C
            { -1,0,8192,0,-1,2048 }//3 D
        };


        //斜め占拠マスのBI埋め
        void BINeighborhood(int xid, Vector3Int putpos, int[,,] cacheBIdata, int listi, List<(int, Vector3Int, int)> ls)
        {
            Vector3Int nextputpos;
            xid--;
            int x = neighborhoodList[xid, 0];
            int z = neighborhoodList[xid, 1];
            int id = neighborhoodList[xid, 2];
            nextputpos = putpos + new Vector3Int(x, 0, z);
            BIdataWrite10_13(nextputpos, id, cacheBIdata, listi, ls);

            x = neighborhoodList[xid, 3];
            z = neighborhoodList[xid, 4];
            id = neighborhoodList[xid, 5];
            nextputpos = putpos + new Vector3Int(x, 0, z);
            BIdataWrite10_13(nextputpos, id, cacheBIdata, listi, ls);
            return;
        }




        //1cellを情報で埋める。0_9bit目のブロックIDに関連するところだけ更新する
        //※注意: 下の式は原本のまま。C#の優先順位では & より + が先に評価されるため
        //  「cache & (mask + blockid)」の意味になる。対象セルがEMPTY(下位10bit全部1)のときは
        //  意図どおり下位10bitがblockidに置き換わる。原本と同一挙動を保つためあえて修正していない。
        public void BIdataWrite0_9(Vector3Int p, int blockid, int[,,] cacheBIdata, int listi, List<(int, Vector3Int, int)> ls)
        {
            int tmp0 = cacheBIdata[p.x, p.y, p.z];
            ls.Add((listi, p, tmp0));
            cacheBIdata[p.x, p.y, p.z] = cacheBIdata[p.x, p.y, p.z] & 0b01111111111111111111110000000000 + blockid;
        }

        //1cellを情報で埋める。10_13bit目のブロックIDに関連するところだけ1に更新する
        public void BIdataWrite10_13(Vector3Int p, int blockid, int[,,] cacheBIdata, int listi, List<(int, Vector3Int, int)> ls)
        {
            if (p.x < 0) return;
            if (p.x >= CONST.CO.WX) return;
            if (p.z < 0) return;
            if (p.z >= CONST.CO.WZ) return;

            int tmp0 = cacheBIdata[p.x, p.y, p.z];
            ls.Add((listi, p, tmp0));
            blockid = blockid & 0b00000000000000000011110000000000;//blockidのうち必要なところのみ使われる
            cacheBIdata[p.x, p.y, p.z] |= blockid;

        }

        ///ここまで
        /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////






        //経路復元の計算をする
        //普通に経路復元するのは簡単で、ddmyの距離を見ながらあり得る方向へ伸ばしていけばおのずと最短経路が求まる。
        //しかし復元途中の経路が邪魔してあり得ない形の経路が復元されることがあるので、経路復元しながらBICacheを埋めていく
        //もしあり得ない経路ができそうなら、いろいろ処理を考える
        //
        //まず経路の最初と最後のブロックは、実際に置き換わるブロックが代入される。
        //BICacheには、最初と最後のブロックの設置を登録しておく。この設置ではBICacheの変更を伴うが、設置判定はしない(コードが使いまわせないのでできない)
        //つぎに1+i番目の経路の復元を、BICacheをベースに設置判定していく
        //設置は逆から埋めていくことになるので普通の設置判定でカバーしきれないことがあるので、今は暫定的に逆方向の道路も設置できるか判定し、順方向&逆方向で両方設置できるなら
        //確実に設置できると判断している。
        //
        //最後にBICacheを戻す操作をして関数がおわる。これをしないと毎フレームdjkしてるので2フレーム以降のdjkの参照するBICacheにゴミが残っている状態になり
        //バグる
        //
        //int startvecID;//始点での道路の向いている方向を直線ブロックIDで表したもの
        //int endvecID;//終点での道路の向いている方向を直線ブロックIDで表したもの
        //int startBlockID;//始点が実際なんのブロックに置き換わるか
        //int endBlockID;//終点が実際なんのブロックに置き換わるか
        //cacheBIdataはHeavyMethodで実体化したのをポインタわたし
        public List<int> Recover(Vector3Int endV3_Local, int endvecID, int endBlockID, Vector3Int startV3_Local, int startvecID, int startBlockID, int[,,] cacheBIdata)
        {
            int ex = endV3_Local.x, ey = endV3_Local.y, ez = endV3_Local.z;
            int pos4th = endvecID;
            keiro = new List<int>();
            if ((ex < 0) | (pos4th < 0)) return keiro;//あり得ない座標なら
            if (djk.ddmy[ex, ey, ez, pos4th] == 999999999) return keiro;//最終地点までの最短距離が確定してないなら
            if (endV3_Local == startV3_Local) return keiro;//同じなら

            //cache関連
            //何回目の操作か,pos,(元の値)
            List<(int, Vector3Int, int)> history_cache = new List<(int, Vector3Int, int)>();
            //まずは始点と終点をどうにかする。設置判定はしない(できない(したくない))
            BICachePutRoad(startV3_Local, startvecID, cacheBIdata, -1, history_cache);
            BICachePutRoad(endV3_Local, endBlockID, cacheBIdata, 0, history_cache);

            //復元、ddmyの距離情報のみを使って、DFSで最短経路を一つ選ぶ(実際はたくさん最短経路があると思われる)
            keiro.Add(djk.exchange4Dto1D(ex, ey, ez, endBlockID));//0番目をいれる、＝最後の道路
            int backlen = djk.ddmy[ex, ey, ez, pos4th];

            STARTV3LOCAL = startV3_Local;//DFSの再帰で毎回引数にいれなくて済むように
            STARTBLOCKID = startBlockID;//DFSの再帰で毎回引数にいれなくて済むように
            bflag = false;//global変数。経路確定時に再帰から抜け出すための
            dfsSteps = 0; dfsAborted = false;//※原作からの修正: DFS暴走対策カウンタ初期化
            DFS(0, ex, ey, ez, pos4th, backlen, cacheBIdata, history_cache);
            //ここの時点でもし経路確定していたらkeiroに経路が
            //もし経路がなかったらkeiroには最後の道路のみがはいっているorなにもはいっていない

            //これでkeiro完成、ここからはcacheを元に戻す
            for (int i = history_cache.Count - 1; i >= 0; i--)
            {
                Vector3Int v3;
                int v;
                (_, v3, v) = history_cache[i];
                cacheBIdata[v3.x, v3.y, v3.z] = v;
            }

            //※原作からの修正: DFSがステップ上限で打ち切られた場合は経路なし扱い(cacheは上のループで全復元済み)
            if (dfsAborted) keiro = new List<int>();

            return keiro;
        }


        //keiro(1D圧縮値のリスト)を(x,y,z,roadType)に展開するヘルパ。移植で追加した唯一のユーティリティ。
        //原本ではKeiroToInstance系がUnityのGameObject生成と同時にこのデコードを行っていた。
        public List<(int x, int y, int z, int roadType)> KeiroToCells(List<int> keiro)
        {
            var cells = new List<(int x, int y, int z, int roadType)>();
            for (int i = 0; i < keiro.Count; i++)
            {
                var (sx, sy, sz, pos4th) = djk.exchange1Dto4D(keiro[i]);
                cells.Add((sx, sy, sz, pos4th));
            }
            return cells;
        }

    }
}
