using System;

namespace rt
{
    public class Ellipsoid : Geometry
    {
        private Vector Center { get; }
        private Vector SemiAxesLength { get; }
        private double Radius { get; }
        public Quaternion Rotation { get; set; } = Quaternion.NONE;

        public Ellipsoid(Vector center, Vector semiAxesLength, double radius, Material material, Color color) : base(material, color)
        {
            Center = center;
            SemiAxesLength = semiAxesLength;
            Radius = radius;
        }

        public Ellipsoid(Vector center, Vector semiAxesLength, double radius, Color color) : base(color)
        {
            Center = center;
            SemiAxesLength = semiAxesLength;
            Radius = radius;
        }

        public Ellipsoid(Ellipsoid e) : this(new Vector(e.Center), new Vector(e.SemiAxesLength), e.Radius, new Material(e.Material), new Color(e.Color))
        {
            Rotation = e.Rotation; // Don't forget to copy rotation
        }

        public override Intersection GetIntersection(Line line, double minDist, double maxDist)
        {
            // 1. TRANSFORM RAY TO LOCAL SPACE
            // Translate the ray origin so the Ellipsoid is at (0,0,0)
            Vector translatedOrigin = line.X0 - Center;

            var qConj = new Quaternion(Rotation.W, -Rotation.X, -Rotation.Y, -Rotation.Z).Normalize();

            // Rotate the ray by the INVERSE of the object's rotation to align with axes.
            // Note: Assuming your Quaternion class has a Conjugate() or Inverse() method.
            // If Rotate() applies Q * v * Q', we need Q' * v * Q here.
            Vector localOrigin = new Vector(translatedOrigin);
            localOrigin.Rotate(qConj);

            Vector localDir = new Vector(line.Dx);
            localDir.Rotate(qConj);

            double a = SemiAxesLength.X * Radius;
            double b = SemiAxesLength.Y * Radius;
            double c = SemiAxesLength.Z * Radius;

            // solve quadratic
            double A = (localDir.X * localDir.X) / (a*a)
                     + (localDir.Y * localDir.Y) / (b*b)
                     + (localDir.Z * localDir.Z) / (c*c);

            double B = 2 * ((localOrigin.X * localDir.X) / (a*a)
                          + (localOrigin.Y * localDir.Y) / (b*b)
                          + (localOrigin.Z * localDir.Z) / (c*c));

            double C = (localOrigin.X * localOrigin.X) / (a*a)
                     + (localOrigin.Y * localOrigin.Y) / (b*b)
                     + (localOrigin.Z * localOrigin.Z) / (c*c)
                     - 1.0;

            double delta = B * B - 4 * A * C;

            if (delta < 0)
                return Intersection.NONE;

            double sqrtDelta = Math.Sqrt(delta);
            double t1 = (-B - sqrtDelta) / (2 * A);
            double t2 = (-B + sqrtDelta) / (2 * A);

            // find closest t valid
            double t = double.PositiveInfinity;
            if (t1 >= minDist && t1 <= maxDist) t = t1;
            if (t2 >= minDist && t2 <= maxDist && t2 < t) t = t2;

            if (double.IsInfinity(t))
                return Intersection.NONE;

            // calculate normal
            // Calculate intersection point in LOCAL space (Sphere center is 0,0,0 here)
            Vector pLocal = localOrigin + (localDir * t);

            // Calculate Normal in LOCAL space
            // Gradient of ellipse: x/a^2, y/b^2, z/c^2
            Vector nLocal = new Vector(
                pLocal.X / (a*a),
                pLocal.Y / (b*b),
                pLocal.Z / (c*c)
            );

            // Transform Normal back to WORLD space
            // We apply the standard Rotation (not inverse) to the normal
            Vector nWorld = new Vector(nLocal);
            nWorld.Rotate(Rotation);
            nWorld.Normalize();

            return new Intersection(true, true, this, line, t, nWorld, base.Material, base.Color);
        }
    }
}