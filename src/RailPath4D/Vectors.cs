using System;

//UnityEngine.Vector2Int / Vector3Int の代替。
//移植元コードが使っているメンバ(x,y,z / 加減算 / 等値比較)のみを忠実に提供する。
namespace RailPath4D
{
    public struct Vector2Int : IEquatable<Vector2Int>
    {
        public int x;
        public int y;

        public Vector2Int(int x, int y)
        {
            this.x = x;
            this.y = y;
        }

        public static Vector2Int operator +(Vector2Int a, Vector2Int b) => new Vector2Int(a.x + b.x, a.y + b.y);
        public static Vector2Int operator -(Vector2Int a, Vector2Int b) => new Vector2Int(a.x - b.x, a.y - b.y);
        public static bool operator ==(Vector2Int a, Vector2Int b) => (a.x == b.x) & (a.y == b.y);
        public static bool operator !=(Vector2Int a, Vector2Int b) => !(a == b);

        public bool Equals(Vector2Int other) => this == other;
        public override bool Equals(object obj) => obj is Vector2Int other && this == other;
        public override int GetHashCode() => x ^ (y << 16);
        public override string ToString() => $"({x}, {y})";
    }

    public struct Vector3Int : IEquatable<Vector3Int>
    {
        public int x;
        public int y;
        public int z;

        public Vector3Int(int x, int y, int z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static Vector3Int operator +(Vector3Int a, Vector3Int b) => new Vector3Int(a.x + b.x, a.y + b.y, a.z + b.z);
        public static Vector3Int operator -(Vector3Int a, Vector3Int b) => new Vector3Int(a.x - b.x, a.y - b.y, a.z - b.z);
        public static bool operator ==(Vector3Int a, Vector3Int b) => (a.x == b.x) & (a.y == b.y) & (a.z == b.z);
        public static bool operator !=(Vector3Int a, Vector3Int b) => !(a == b);

        public bool Equals(Vector3Int other) => this == other;
        public override bool Equals(object obj) => obj is Vector3Int other && this == other;
        public override int GetHashCode() => x ^ (y << 10) ^ (z << 20);
        public override string ToString() => $"({x}, {y}, {z})";
    }
}
