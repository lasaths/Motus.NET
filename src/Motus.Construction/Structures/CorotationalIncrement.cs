namespace Motus.Construction.Structures;

public sealed partial class PreparedFrame
{
    internal sealed record IncrementResult(double[] U, double PeakM, double Residual, int Iterations);

    internal readonly record struct Vec3D(double X, double Y, double Z)
    {
        public static Vec3D operator +(Vec3D a, Vec3D b) => new(a.X+b.X,a.Y+b.Y,a.Z+b.Z);
        public static Vec3D operator -(Vec3D a, Vec3D b) => new(a.X-b.X,a.Y-b.Y,a.Z-b.Z);
        public static Vec3D operator *(Vec3D a, double s) => new(a.X*s,a.Y*s,a.Z*s);
        public double Dot(Vec3D b) => X*b.X+Y*b.Y+Z*b.Z;
        public Vec3D Cross(Vec3D b) => new(Y*b.Z-Z*b.Y,Z*b.X-X*b.Z,X*b.Y-Y*b.X);
        public double Length => Math.Sqrt(Dot(this));
        public Vec3D Unit() => Length > 1e-10 ? this*(1/Length) : throw new ArithmeticException("Collapsed moving frame");
        public Vec3D Turn(Vec3D w)
        {
            var a = w.Length;
            var c = w.Cross(this);
            return a < 1e-5 ? this+c+w.Cross(c)*.5
                : this+c*(Math.Sin(a)/a)+w.Cross(c)*((1-Math.Cos(a))/(a*a));
        }
    }

    readonly record struct BasicStrain(double Extension, Vec3D A, Vec3D B);

    BasicStrain Deformation(Elem e, double[] x)
    {
        Vec3D Row(int i) => new(e.T[i,0],e.T[i,1],e.T[i,2]);
        var ex = Row(0); var ey = Row(1); var ez = Row(2);
        var a = new Vec3D(x[3],x[4],x[5]);
        var b = new Vec3D(x[6],x[7],x[8]);
        var pa = pos[e.A]; var pb = pos[e.B];
        var ra = new Vec3D(e.Start.X-pa.X,e.Start.Y-pa.Y,e.Start.Z-pa.Z);
        var rb = new Vec3D(e.End.X-pb.X,e.End.Y-pb.Y,e.End.Z-pb.Z);
        var chord = ex*e.L + new Vec3D(x[0],x[1],x[2]) + (rb.Turn(b)-rb) - (ra.Turn(a)-ra);
        var i = chord.Unit();
        var k = i.Cross(ey.Turn(a)+ey.Turn(b)).Unit();
        var j = k.Cross(i);
        Vec3D Log(Vec3D w)
        {
            var u = ex.Turn(w); var v = ey.Turn(w); var z = ez.Turn(w);
            var skew = new Vec3D(k.Dot(v)-j.Dot(z),i.Dot(z)-k.Dot(u),j.Dot(u)-i.Dot(v))*.5;
            var cosine = (i.Dot(u)+j.Dot(v)+k.Dot(z)-1)*.5;
            if (!(cosine > 0)) throw new ArithmeticException("Local rotation outside small-strain range");
            var sine = skew.Length;
            return sine < 1e-9 ? skew : skew*(Math.Atan2(sine,cosine)/sine);
        }
        return new(chord.Length-e.L,Log(a),Log(b));
    }

    internal sealed record MountedMass(string Member, double T, double Kg, Vec3D Base, Vec3D Centre);
    internal sealed record GravityState(Vec3D Mount, Vec3D Centre, Vec3D Moment, Vec3D Point);

    // Interpolate the section with the same Hermite operators used for linear point loads.
    // The base and mass centre are reference world coordinates at a fixed joint posture.
    internal GravityState MountedState(MountedMass mass, double[] u)
    {
        var (index, xi) = Locate(mass.Member,mass.T);
        var e = elements[index];
        var (n,dn) = Shape(xi,e.L);
        var local = new double[12];
        Array.Copy(u,6*e.A,local,0,6);
        Array.Copy(u,6*e.B,local,6,6);
        local = FrameKernel.MultiplyVec(e.T,local);
        Vec3D World(double[,] matrix)
        {
            var a = FrameKernel.MultiplyVec(matrix,local);
            var b = RotateBack(e.T,a[0],a[1],a[2]);
            return new(b[0],b[1],b[2]);
        }
        var a = new Vec3D(e.Start.X,e.Start.Y,e.Start.Z);
        var b = new Vec3D(e.End.X,e.End.Y,e.End.Z);
        var reference = a+(b-a)*xi;
        var point = reference+World(n);
        var angle = World(dn);
        var mount = point+(mass.Base-reference).Turn(angle);
        var centre = mount+(mass.Centre-mass.Base).Turn(angle);
        var (gx,gy,gz) = Model.Gravity;
        return new(mount,centre,(centre-point).Cross(new Vec3D(gx,gy,gz)*mass.Kg),point);
    }

    internal IncrementResult MountedGravityIncrement(MountedMass mass, int steps = 12)
    {
        if (!double.IsFinite(mass.Kg) || mass.Kg < 0 || !double.IsFinite(mass.T) ||
            mass.T < 0 || mass.T > 1 || !double.IsFinite(mass.Base.Length+mass.Centre.Length))
            throw new ArgumentException("Invalid mounted mass, station or pose.");
        return CorotationalIncrement(SelfWeight!,steps,40,mass);
    }

    // Fixed equivalent nodal loads about the retained linear construction equilibrium.
    internal IncrementResult CorotationalIncrement(FrameSolution loaded, int steps = 12, int cap = 40, MountedMass? mass = null)
    {
        if (steps < 1 || cap < 1) throw new ArgumentOutOfRangeException();
        if (loaded.Frame != this || SelfWeight is not { } initial || Status != FrameStatus.Success)
            throw new ArgumentException("Expected a solved load case on this frame.");
        if (elements.Any(e => e.Idx != null) || springs.Any(s => s != 0))
            throw new NotSupportedException("Only rigid connections and fixed or free DOFs are supported.");
        var q = (double[])initial.U.Clone();
        var external = new double[q.Length];
        var baseline = new double[q.Length];
        var origin = new BasicStrain[elements.Count];
        static double[] Local(Elem e, double[] u)
        {
            var x = new double[9];
            for (int d=0; d<3; d++)
            {
                x[d] = u[6*e.B+d]-u[6*e.A+d];
                x[d+3] = u[6*e.A+3+d];
                x[d+6] = u[6*e.B+3+d];
            }
            return x;
        }
        for (int n=0; n<elements.Count; n++)
        {
            var e = elements[n];
            origin[n] = Deformation(e,Local(e,q));
            var delta = new double[12];
            for (int d=0; d<12; d++)
            {
                var idx = 6*(d<6 ? e.A : e.B)+d%6;
                delta[d] = loaded.U[idx]-q[idx];
            }
            Scatter(external,e.A,e.B,FrameKernel.MultiplyVec(e.Kg,delta));
        }

        if (mass != null && !ReferenceEquals(loaded,initial))
            throw new ArgumentException("Mounted gravity replaces the applied robot wrench.");
        double fraction = 0;
        // Differentiate the gravity potential on the twelve DOFs of the attachment
        // element. The same potential is evaluated on every line-search trial.
        double GravityEnergy(double[] u, double[]? gradient, StiffnessFactor? tangent)
        {
            if (mass is null || fraction == 0 || mass.Kg == 0) return 0;
            var e = elements[Locate(mass.Member,mass.T).Ei];
            var (gx,gy,gz) = Model.Gravity;
            var force = new Vec3D(gx,gy,gz)*(mass.Kg*fraction);
            double Potential() => -force.Dot(MountedState(mass,u).Centre-mass.Centre);
            var value = Potential();
            if (gradient == null) return value;
            int Id(int i) => (i<6 ? e.A : e.B)*6+i%6;
            double H(int i) => 1e-4*(i%6<3 ? e.L : 1);
            double Sample(int i,int di,int j,int dj)
            {
                var a = Id(i); var b = Id(j);
                var x = u[a]; var y = u[b];
                try
                {
                    u[a] += di*H(i);
                    u[b] += dj*H(j);
                    return Potential();
                }
                finally { u[a]=x; u[b]=y; }
            }
            for (int i=0;i<12;i++)
            {
                var row = map[Id(i)];
                if (row<0) continue;
                var plus = Sample(i,1,i,0); var minus = Sample(i,-1,i,0);
                gradient[Id(i)] += (plus-minus)/(2*H(i));
                if (tangent == null) continue;
                tangent.Add(row,row,(plus+minus-2*value)/(H(i)*H(i)));
                for (int j=0;j<i;j++)
                {
                    var col = map[Id(j)];
                    if (col<0) continue;
                    var entry = (Sample(i,1,j,1)+Sample(i,-1,j,-1)-Sample(i,-1,j,1)-Sample(i,1,j,-1))/(4*H(i)*H(j));
                    tangent.Add(row,col,entry);
                    tangent.Add(col,row,entry);
                }
            }
            return value;
        }

        double Assemble(double[] u, double[]? gradient, StiffnessFactor? tangent)
        {
            double total = 0;
            for (int n=0; n<elements.Count; n++)
            {
                var e = elements[n];
                var x = Local(e,u);
                var p = initial.EndF[n];
                double Energy()
                {
                    var r = Deformation(e,x);
                    var dl = r.Extension-origin[n].Extension;
                    var a = r.A-origin[n].A;
                    var b = r.B-origin[n].B;
                    var twist = b.X-a.X;
                    static double Bend(double v, double w) => v*v+v*w+w*w;
                    return (e.EA*dl*dl+e.GJ*twist*twist+4*e.EIy*Bend(a.Y,b.Y)
                        +4*e.EIz*Bend(a.Z,b.Z))/(2*e.L)
                        +p[6]*dl+p[9]*twist+p[4]*a.Y+p[5]*a.Z+p[10]*b.Y+p[11]*b.Z;
                }
                var e0 = Energy();
                total += e0;
                if (gradient is null) continue;
                var h = new double[9];
                var g = new double[9];
                var k = new double[9,9];
                for (int i=0;i<9;i++) h[i] = 2e-6*(i<3 ? e.L : 1);
                double Probe(int i,int di,int j,int dj)
                {
                    var old = x[i]; var other = x[j];
                    x[i] += di*h[i]; x[j] += dj*h[j];
                    var value = Energy();
                    x[i] = old; x[j] = other;
                    return value;
                }
                for (int i=0;i<9;i++)
                {
                    var plus = Probe(i,1,i,0); var minus = Probe(i,-1,i,0);
                    g[i] = (plus-minus)/(2*h[i]);
                    if (tangent is null) continue;
                    k[i,i] = (plus+minus-2*e0)/(h[i]*h[i]);
                    for (int j=0;j<i;j++)
                        k[i,j] = k[j,i] = (Probe(i,1,j,1)+Probe(i,-1,j,-1)
                            -Probe(i,1,j,-1)-Probe(i,-1,j,1))/(4*h[i]*h[j]);
                }
                int Global(int d) => 6*(d<6 ? e.A : e.B)+d%6;
                static int Index(int d) => d<6 ? d : d<9 ? d-6 : d-3;
                for (int i=0;i<12;i++)
                {
                    var row = Global(i);
                    var sign = i<3 ? -1 : 1;
                    gradient[row] += sign*g[Index(i)];
                    if (tangent is null || map[row]<0) continue;
                    for (int j=0;j<12;j++)
                        if (map[Global(j)]>=0)
                            tangent.Add(map[row],map[Global(j)],sign*(j<3 ? -1 : 1)*k[Index(i),Index(j)]);
                }
            }
            return total + GravityEnergy(u,gradient,tangent);
        }

        Assemble(q,baseline,null);
        int iterations = 0;
        double residual = 0;
        for (int step=1;step<=steps;step++)
        {
            fraction = (double)step/steps;
            var target = baseline.Select((v,i)=>v+external[i]*step/steps).ToArray();
            for (int it=0;;it++)
            {
                if (it>=cap) throw new ArithmeticException($"Newton limit at step {step}/{steps}");
                iterations++;
                var tangent = new StiffnessFactor(freeCount,Model.Storage);
                var grad = new double[q.Length];
                var energy = Assemble(q,grad,tangent);
                var rhs = new double[freeCount];
                for (int i=0;i<q.Length;i++) if (map[i]>=0) rhs[map[i]]=target[i]-grad[i];
                if (tangent.Factorise(out _)>=0) throw new ArithmeticException($"Non-positive tangent at step {step}");
                residual = rhs.Select(v=>Math.Abs(v)).DefaultIfEmpty().Max();
                if (!double.IsFinite(residual)) throw new ArithmeticException("Non-finite residual");
                if (residual <= 2e-6) break;
                var delta = tangent.Solve(rhs);
                var descent = rhs.Select((v,i)=>v*delta[i]).Sum();
                for (int cut=0;;cut++)
                {
                    if (cut==16) throw new ArithmeticException($"Line search failed at step {step}");
                    var scale = Math.Pow(.5,cut);
                    var trial = (double[])q.Clone();
                    double work = 0;
                    for (int i=0;i<q.Length;i++) if (map[i]>=0)
                    {
                        var dx = scale*delta[map[i]];
                        trial[i]+=dx;
                        work+=target[i]*dx;
                    }
                    if (Assemble(trial,null,null)-energy-work <= 1e-13-1e-4*scale*descent)
                    { q=trial; break; }
                }
            }
        }
        return new(q,NodalPeak(q),residual,iterations);
    }

    internal IEnumerable<MemberWrench> RecoverPointLoads(FrameSolution state)
    {
        if (state.Frame != this) throw new ArgumentException("Frame mismatch");
        for (int n=0;n<elements.Count;n++)
        {
            if (state.Points[n] is not { } points) continue;
            var e = elements[n];
            var id = Model.Members[e.Member].Id;
            foreach (var (xi,f,m) in points)
            {
                var force = RotateBack(e.T,f[0],f[1],f[2]);
                var moment = RotateBack(e.T,m[0],m[1],m[2]);
                yield return new MemberWrench(id,(n-memberIndex[id]+xi)/ne,
                    force[0],force[1],force[2],moment[0],moment[1],moment[2]);
            }
        }
    }

    internal static double NodalPeak(double[] q) => Enumerable.Range(0,q.Length/6)
        .Max(i=>FrameSolution.Norm(q[6*i],q[6*i+1],q[6*i+2]));
}
