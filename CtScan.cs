using System;
using System.IO;
using System.Text.RegularExpressions;

namespace rt;

public class CtScan: Geometry
{
    private readonly Vector _position;
    private readonly double _scale;
    private readonly ColorMap _colorMap;
    private readonly byte[] _data;

    private readonly int[] _resolution = new int[3];
    private readonly double[] _thickness = new double[3];
    private readonly Vector _v0;
    private readonly Vector _v1;

    public CtScan(string datFile, string rawFile, Vector position, double scale, ColorMap colorMap) : base(Color.NONE)
    {
        _position = position;
        _scale = scale;
        _colorMap = colorMap;

        var lines = File.ReadLines(datFile);
        foreach (var line in lines)
        {
            var kv = Regex.Replace(line, "[:\\t ]+", ":").Split(":");
            if (kv[0] == "Resolution")
            {
                _resolution[0] = Convert.ToInt32(kv[1]);
                _resolution[1] = Convert.ToInt32(kv[2]);
                _resolution[2] = Convert.ToInt32(kv[3]);
            } else if (kv[0] == "SliceThickness")
            {
                _thickness[0] = Convert.ToDouble(kv[1]);
                _thickness[1] = Convert.ToDouble(kv[2]);
                _thickness[2] = Convert.ToDouble(kv[3]);
            }
        }

        _v0 = position;
        _v1 = position + new Vector(_resolution[0]*_thickness[0]*scale, _resolution[1]*_thickness[1]*scale, _resolution[2]*_thickness[2]*scale);

        var len = _resolution[0] * _resolution[1] * _resolution[2];
        _data = new byte[len];
        using FileStream f = new FileStream(rawFile, FileMode.Open, FileAccess.Read);
        if (f.Read(_data, 0, len) != len)
        {
            throw new InvalidDataException($"Failed to read the {len}-byte raw data");
        }
    }
    
    private ushort Value(int x, int y, int z)
    {
        if (x < 0 || y < 0 || z < 0 || x >= _resolution[0] || y >= _resolution[1] || z >= _resolution[2])
        {
            return 0;
        }

        return _data[z * _resolution[1] * _resolution[0] + y * _resolution[0] + x];
    }

    public override Intersection GetIntersection(Line line, double minDist, double maxDist)
    {
        Vector rayOrigin = line.X0;
        Vector rayDirection = line.Dx;

        // First get intersection with the bounding box
        double tMinX = (_v0.X - rayOrigin.X) / rayDirection.X;
        double tMaxX = (_v1.X - rayOrigin.X) / rayDirection.X;
        if (tMinX > tMaxX) (tMinX, tMaxX) = (tMaxX, tMinX);

        double tMinY = (_v0.Y - rayOrigin.Y) / rayDirection.Y;
        double tMaxY = (_v1.Y - rayOrigin.Y) / rayDirection.Y;
        if (tMinY > tMaxY) (tMinY, tMaxY) = (tMaxY, tMinY);

        double tMinZ = (_v0.Z - rayOrigin.Z) / rayDirection.Z;
        double tMaxZ = (_v1.Z - rayOrigin.Z) / rayDirection.Z;
        if (tMinZ > tMaxZ) (tMinZ, tMaxZ) = (tMaxZ, tMinZ);

        double tNear = Math.Max(Math.Max(tMinX, tMinY), tMinZ);
        double tFar = Math.Min(Math.Min(tMaxX, tMaxY), tMaxZ);

        // No intersection or the object is too far away or behind the camera
        if (tNear > tFar || tFar < minDist || tNear > maxDist)
        {
            return Intersection.NONE;
        }

        tNear = Math.Max(tNear, minDist);
        tFar = Math.Min(tFar, maxDist);

        // Pick an appropriate step size to be safe when ray-sampling - pick the lowest thickness, scale it
        // to the appropriate size and halve it to be safe
        double stepSize = Math.Min(Math.Min(_thickness[0], _thickness[1]), _thickness[2]) * _scale * 0.5;
        double t = tNear;

        // Computing the color of the material, we initialize with empty color
        Color accumulatedColor = new Color(0, 0, 0, 0);
        double accumulatedAlpha = 0.0;
        Vector firstIntersectionNormal = null;
        double firstIntersectionT = 0;
        bool hasIntersection = false;

        while (t <= tFar && accumulatedAlpha < 0.95)
        {
            // Step through the CT Scan
            Vector currentPos = rayOrigin + rayDirection * t;

            if (currentPos.X >= _v0.X && currentPos.X <= _v1.X &&
                currentPos.Y >= _v0.Y && currentPos.Y <= _v1.Y &&
                currentPos.Z >= _v0.Z && currentPos.Z <= _v1.Z)
            {
                Color voxelColor = GetColor(currentPos);
                // We hit something
                if (voxelColor.Alpha > 0.01)
                {
                    // Getting the normal at the first intersection
                    if (!hasIntersection)
                    {
                        firstIntersectionT = t;
                        firstIntersectionNormal = GetNormal(currentPos);
                        hasIntersection = true;
                    }

                    // calculate density (Beer-Lambert Law)
                    double density = voxelColor.Alpha;
                    double voxelAlphaContribution = density * 0.4;

                    // Calculate compounded color
                    double remainingTransparency = 1.0 - accumulatedAlpha;
                    double actualContribution = voxelAlphaContribution * remainingTransparency;

                    accumulatedColor = accumulatedColor + voxelColor * actualContribution;

                    accumulatedAlpha += actualContribution;
                }
            }

            // Next iteration
            t += stepSize;
        }

        // If we hit something solid
        if (hasIntersection && accumulatedAlpha > 0.05)
        {
            // numbers to look like the walnut from Teams
            var ambientNr = 0.1;
            var diffuseNr = 0.4;
            var specularNr = 0.7;

            var alpha = 1;

            // Default shininess value = 100
            var volumeMaterial = new Material(
                new Color(ambientNr, ambientNr, ambientNr, alpha),
                new Color(diffuseNr, diffuseNr, diffuseNr, alpha),
                new Color(specularNr, specularNr, specularNr, alpha),
                100
            );

            return new Intersection(true,
                true,
                this,
                line,
                firstIntersectionT,
                firstIntersectionNormal,
                volumeMaterial,
                accumulatedColor * accumulatedAlpha);
        }

        return Intersection.NONE;
    }

    private int[] GetIndexes(Vector v)
    {
        return new []{
            (int)Math.Floor((v.X - _position.X) / _thickness[0] / _scale), 
            (int)Math.Floor((v.Y - _position.Y) / _thickness[1] / _scale),
            (int)Math.Floor((v.Z - _position.Z) / _thickness[2] / _scale)};
    }
    private Color GetColor(Vector v)
    {
        int[] idx = GetIndexes(v);

        ushort value = Value(idx[0], idx[1], idx[2]);
        return _colorMap.GetColor(value);
    }

    private Vector GetNormal(Vector v)
    {
        int[] idx = GetIndexes(v);
        double x0 = Value(idx[0] - 1, idx[1], idx[2]);
        double x1 = Value(idx[0] + 1, idx[1], idx[2]);
        double y0 = Value(idx[0], idx[1] - 1, idx[2]);
        double y1 = Value(idx[0], idx[1] + 1, idx[2]);
        double z0 = Value(idx[0], idx[1], idx[2] - 1);
        double z1 = Value(idx[0], idx[1], idx[2] + 1);

        return new Vector(x1 - x0, y1 - y0, z1 - z0).Normalize();
    }
}