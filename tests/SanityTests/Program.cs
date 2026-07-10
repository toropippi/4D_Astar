//RailPath4D の自己完結サニティテスト。
//移植時の等価性検証(原本との差分比較)はtempハーネスで実施済み(313+ケース完全一致)。
//このテストはライブラリ単体で「経路が仕様どおり合法か」を恒久的に確認するためのもの。
//  ・遷移の合法性: 連続するタイルが遷移テーブル(nxtList相当)上つながっているか
//  ・45度制約: 遷移テーブル検証に内包される(90度遷移はテーブルに存在しない)
//  ・コスト整合: 報告距離 = タイルごとのセル内経路長の合計
//  ・斜め1/4占有: 占有ビットが立つマスに斜め系タイルが置かれないこと
using System;
using System.Collections.Generic;
using RailPath4D;

class Program
{
    const int WX = 80, WY = 32, WZ = 80;
    const int EMPTY = 1023;
    const int BUILDING = 1 << 18;

    //Djk.cs の遷移テーブルと同一(検証用に独立して持つ)
    static readonly int[] nxtListList = { 0, 4, 6, 2, 7, 3, 1, 5, 7, 4, 1, 4, 0, 3, 0, 5, 7, 2, 5, 2, 3, 6, 1, 6, 6, 2, 0, 4, 2, 6, 4, 0 };
    static readonly int[,] nxtList = new int[8, 5] {
        { 0,8,10,26,31 },
        { 6,14,19,-1,-1 },
        { 3,20,22,25,28 },
        { 5,9,17,-1,-1 },
        { 1,13,15,27,30 },
        { 7,11,23,-1,-1 },
        { 2,16,18,24,29 },
        { 4,12,21,-1,-1 }
    };
    static readonly int[,] dxyz = new int[,] {
        { 0,0,1,10},{ 0,0,-1,10},{ 1,0,0,10},{ -1,0,0,10},
        { 1,0,1,14},{ -1,0,-1,14},{ -1,0,1,14},{ 1,0,-1,14},
        { 0,0,1,12},{ -1,0,-1,12},{ 0,0,1,12},{ 1,0,-1,12},
        { 1,0,1,12},{ 0,0,-1,12},{ -1,0,1,12},{ 0,0,-1,12},
        { 1,0,0,12},{ -1,0,-1,12},{ 1,0,0,12},{ -1,0,1,12},
        { -1,0,0,12},{ 1,0,1,12},{ -1,0,0,12},{ 1,0,-1,12},
        { 1,0,0,11},{ -1,0,0,11},{ 0,0,1,11},{ 0,0,-1,11},
        { -1,-1,0,11},{ 1,-1,0,11},{ 0,-1,-1,11},{ 0,-1,1,11},
    };

    static int fails = 0;

    static void Main()
    {
        var finder = new RailPathFinder();

        //---- 1. 直線(z方向) ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            var k = finder.FindPath(V(10, 5, 10), 0, 0, V(10, 5, 30), 0, 0, map);
            Check("straight-z: path found", k.Count == 21);
            Check("straight-z: dist==200", finder.djk.ddmy[10, 5, 30, 0] == 200);
            CheckLegal("straight-z", finder, k, 0);
        }

        //---- 2. 斜め45度 ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            var k = finder.FindPath(V(10, 5, 10), 4, 4, V(30, 5, 30), 4, 4, map);
            Check("diagonal: path found", k.Count == 21);
            Check("diagonal: dist==280", finder.djk.ddmy[30, 5, 30, 4] == 280);
            CheckLegal("diagonal", finder, k, 4);
        }

        //---- 3. 90度は曲がれない(45度ずつ)。直角に折れる目的地でも遷移は45度刻み ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            var k = finder.FindPath(V(10, 5, 10), 0, 0, V(35, 5, 22), 2, 2, map);
            Check("turn45: path found", k.Count >= 2);
            CheckLegal("turn45", finder, k, 2);//合法性チェック=90度遷移が混ざっていれば失敗する
        }

        //---- 4. 穴あき壁の迂回 ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            for (int x = 1; x < WX - 1; x++)
                for (int y = 0; y < WY; y++)
                    if (x != 33) map[x, y, 20] = BUILDING + 5;
            var k = finder.FindPath(V(10, 5, 10), 0, 0, V(10, 5, 30), 0, 0, map);
            Check("wall-hole: path found", k.Count >= 2);
            CheckLegal("wall-hole", finder, k, 0);
            bool throughHole = true;
            foreach (var c in finder.Decode(k))
                if (c.z == 20 && c.x != 33) throughHole = false;
            Check("wall-hole: passes through the hole (x==33)", throughHole);
        }

        //---- 5. 到達不能(箱詰め) ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            for (int x = 8; x <= 12; x++)
                for (int y = 3; y <= 7; y++)
                    for (int z = 8; z <= 12; z++)
                        if (x == 8 || x == 12 || y == 3 || y == 7 || z == 8 || z == 12)
                            map[x, y, z] = BUILDING + 9;
            var k = finder.FindPath(V(10, 5, 10), 0, 0, V(40, 5, 40), 0, 0, map);
            Check("unreachable: no path (keiro<2)", k.Count < 2);
        }

        //---- 6. 坂道(y+1へ)。経路に坂タイル(24～31)が含まれ、遷移も合法 ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            var k = finder.FindPath(V(10, 5, 10), 0, 0, V(10, 6, 30), 0, 0, map);
            Check("slope: path found", k.Count >= 2);
            CheckLegal("slope", finder, k, 0);
            bool hasSlope = false;
            foreach (var c in finder.Decode(k))
                if (c.roadType >= 24 && c.roadType < 32) hasSlope = true;
            Check("slope: contains slope tile 24-31", hasSlope);
        }

        //---- 7. 斜め1/4占有: 占有ビットが全部立った領域では斜め系タイルは置けない ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            for (int x = 15; x <= 25; x++)
                for (int z = 15; z <= 25; z++)
                    map[x, 5, z] = EMPTY | 1024 | 2048 | 4096 | 8192;
            var k = finder.FindPath(V(10, 5, 10), 4, 4, V(30, 5, 30), 4, 4, map);
            Check("diag-occupancy: path found", k.Count >= 2);
            CheckLegal("diag-occupancy", finder, k, 4);
            //占有領域内に置かれるのは直線グループ(SetRoadCheckMain0適用タイル)だけのはず
            var main0 = new HashSet<int> { 0, 1, 2, 3, 9, 11, 12, 14, 17, 19, 21, 23 };
            bool ok = true;
            foreach (var c in finder.Decode(k))
                if (c.x >= 15 && c.x <= 25 && c.z >= 15 && c.z <= 25 && c.y == 5)
                    if (!main0.Contains(c.roadType) && !(c.roadType >= 24 && c.roadType < 32)) ok = false;
            Check("diag-occupancy: no diagonal/curve tile inside occupied area", ok);
            //斜めに直進した場合(280)より遠回りになっているはず
            Check("diag-occupancy: detour costs more than 280", finder.djk.ddmy[30, 5, 30, 4] > 280);
        }

        //---- 8. 同一マス・同一方向(start==end) ----
        {
            var map = RailPathFinder.CreateEmptyMap();
            var k = finder.FindPath(V(10, 5, 10), 0, 0, V(10, 5, 10), 0, 0, map);
            Check("same-state: empty keiro", k.Count == 0);
        }

        Console.WriteLine();
        Console.WriteLine(fails == 0 ? "ALL SANITY TESTS PASSED" : $"{fails} TEST(S) FAILED");
        Environment.Exit(fails == 0 ? 0 : 1);
    }

    static Vector3Int V(int x, int y, int z) => new Vector3Int(x, y, z);

    static void Check(string name, bool cond)
    {
        Console.WriteLine((cond ? "[ OK ] " : "[FAIL] ") + name);
        if (!cond) fails++;
    }

    //keiroの合法性チェック。
    //keiroは終点→始点の順。start→end方向に走査し、
    //  ・次タイルのroadTypeが遷移テーブル上で接続可能か(90度遷移はここで弾かれる)
    //  ・座標差分がdxyz(+上り坂のy補正)と一致するか
    //  ・コスト合計が探索の報告距離と一致するか
    //を確認する。※keiro[0]はendBlockID、末尾はstartBlockIDが入る仕様のため、
    //このチェッカーはvecIDとblockIDが等しいテストケース(0～7)でのみ使うこと。
    static void CheckLegal(string name, RailPathFinder finder, List<int> keiro, int endvecID)
    {
        if (keiro.Count < 2) { Check($"{name}: legality (path too short)", false); return; }
        var cells = finder.Decode(keiro);
        cells.Reverse();//start→end順にする

        bool legal = true;
        string reason = "";
        int cost = 0;
        for (int i = 0; i + 1 < cells.Count; i++)
        {
            var a = cells[i];
            var b = cells[i + 1];
            //遷移テーブル: bのtypeがaのtypeから接続可能なリストに含まれるか
            bool listed = false;
            for (int j = 0; j < 5; j++)
                if (nxtList[nxtListList[a.roadType], j] == b.roadType) listed = true;
            if (!listed) { legal = false; reason = $"transition {a.roadType}->{b.roadType} not in table (i={i})"; break; }
            //座標差分
            int dy = (a.roadType >= 24 && a.roadType < 28) ? 1 : 0;
            int ddx = dxyz[b.roadType, 0], ddy = dy + dxyz[b.roadType, 1], ddz = dxyz[b.roadType, 2];
            if (b.x - a.x != ddx || b.y - a.y != ddy || b.z - a.z != ddz)
            { legal = false; reason = $"delta mismatch at i={i}: type{b.roadType} expects({ddx},{ddy},{ddz}) got({b.x - a.x},{b.y - a.y},{b.z - a.z})"; break; }
            cost += dxyz[b.roadType, 3];
        }
        Check($"{name}: transitions legal" + (legal ? "" : $" [{reason}]"), legal);

        if (legal)
        {
            var end = cells[cells.Count - 1];
            int reported = finder.djk.ddmy[end.x, end.y, end.z, endvecID];
            Check($"{name}: cost sum {cost} == reported {reported}", cost == reported);
        }
    }
}
