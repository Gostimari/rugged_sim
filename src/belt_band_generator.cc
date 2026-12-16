/*
 * Generates a continuous, closed track band wrapped around the belt
 * wheels of one robot, as a single mesh (belt_band.dae for the vl400,
 * bunker_belt_band.dae for the bunker).
 *
 * The band is the convex hull of the belt circles, extruded laterally
 * (y in [-w/2, w/2]) and radially inwards by the band thickness. It is
 * attached statically to the track links; only the cleats animate.
 *
 * Coordinates are the track link frame, matching the <wheel> elements
 * of the TrackVisual plugin in the robot's xacro. The defaults are the
 * vl400 geometry; --circle/--half-width/--thickness override them.
 */

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace
{

constexpr double kPi = 3.14159265358979323846;

struct Circle
{
  double x;
  double z;
  double r;
};

struct Point
{
  double x;
  double z;
};

// Belt circles (x, z, r) in the track link frame. Radii include the
// plate offset: the band surface is exactly where the animated cleats
// ride. Defaults are the vl400 geometry.
std::vector<Circle> gCircles = {
  {0.555, 0.501, 0.49},   // rear visual wheel
  {1.005, 0.501, 0.49},   // main drive wheel
  {1.755, 0.25, 0.24},    // front support wheel
};

double gHalfWidth = 0.15;   // band lateral half width [m]
double gThickness = 0.025;  // band radial thickness [m]
std::string gLabel = "vl400";
// Optional explicit loop: "x,z x,z ..." in the track link frame, used
// instead of the circle hull when given (for shapes the hull of circles
// cannot represent, e.g. the bunker track's straight front ramp).
std::vector<Point> gPolygon;
constexpr std::size_t kArcSamples = 32;

bool ParsePolygon(const std::string &_text, std::vector<Point> &_out)
{
  _out.clear();
  std::size_t i = 0;
  while (i < _text.size())
  {
    if (std::isspace(static_cast<unsigned char>(_text[i])) || _text[i] == ',')
    {
      ++i;
      continue;
    }
    const std::size_t start = i;
    while (i < _text.size() && !std::isspace(static_cast<unsigned char>(_text[i])))
    {
      ++i;
    }
    Point p{};
    if (std::sscanf(_text.substr(start, i - start).c_str(), "%lf,%lf",
                    &p.x, &p.z) != 2)
    {
      return false;
    }
    if (!_out.empty() && std::hypot(p.x - _out.back().x, p.z - _out.back().z) < 1e-6)
    {
      continue;
    }
    _out.push_back(p);
  }
  if (!_out.empty())
  {
    const auto &first = _out.front();
    const auto &last = _out.back();
    if (std::hypot(first.x - last.x, first.z - last.z) < 1e-6)
    {
      _out.pop_back();
    }
  }
  return _out.size() >= 3;
}

void CircleTangent(const Circle &a, const Circle &b, bool upper,
                   Point &pa, Point &pb, double &nx, double &nz)
{
  const double dx = b.x - a.x;
  const double dz = b.z - a.z;
  const double d = std::hypot(dx, dz);
  // Unit normal of the external tangent: both tangent points sit at
  // a.r*n and b.r*n, so (b - a + (b.r - a.r)*n) must be perpendicular to
  // n, i.e. u.n = (a.r - b.r)/d. Using the opposite sign (as this did)
  // is harmless while both radii are equal, but with the small front
  // roller it tilts the "tangent" by >20 deg and the band gets a hard
  // kink right next to it.
  const double k = (a.r - b.r) / d;
  const double s = std::sqrt(std::max(1.0 - k * k, 0.0));
  const double dhx = dx / d;
  const double dhz = dz / d;
  const double n1x = k * dhx - s * dhz;
  const double n1z = k * dhz + s * dhx;
  const double n2x = k * dhx + s * dhz;
  const double n2z = k * dhz - s * dhx;
  if (upper ? (n1z > n2z) : (n1z < n2z))
  {
    nx = n1x;
    nz = n1z;
  }
  else
  {
    nx = n2x;
    nz = n2z;
  }
  pa = {a.x + a.r * nx, a.z + a.r * nz};
  pb = {b.x + b.r * nx, b.z + b.r * nz};
}

// Convex hull boundary of the circles, traversed clockwise in the x-z
// plane starting at the bottom of the rightmost circle (same traversal
// as the TrackVisual system, so cleats and band share the same loop).
std::vector<Point> LoopPolygon()
{
  std::vector<Circle> c = gCircles;
  std::sort(c.begin(), c.end(),
            [](const Circle &a, const Circle &b) { return a.x < b.x; });

  auto buildChain = [&c](bool upper)
  {
    std::vector<std::size_t> chain;
    for (std::size_t i = 0; i < c.size(); ++i)
    {
      while (chain.size() >= 2)
      {
        const auto &a = c[chain[chain.size() - 2]];
        const auto &b = c[chain.back()];
        Point pa, pb;
        double nx, nz;
        CircleTangent(a, c[i], upper, pa, pb, nx, nz);
        const double f = (b.x - pa.x) * nx + (b.z - pa.z) * nz;
        if (f <= -b.r + 1e-9)
        {
          chain.pop_back();
        }
        else
        {
          break;
        }
      }
      chain.push_back(i);
    }
    return chain;
  };

  const auto lower = buildChain(false);
  const auto upper = buildChain(true);

  std::vector<Point> pts;
  double angle = -0.5 * kPi;
  const auto &right = c[lower.back()];
  pts.push_back({right.x, right.z - right.r});

  auto appendArc = [&](const Circle &circ, double theta)
  {
    double target = theta;
    while (target > angle)
    {
      target -= 2.0 * kPi;
    }
    const double span = angle - target;
    for (std::size_t k = 1; k <= kArcSamples; ++k)
    {
      const double a = angle - span * static_cast<double>(k) / kArcSamples;
      pts.push_back({circ.x + circ.r * std::cos(a),
                     circ.z + circ.r * std::sin(a)});
    }
    angle = target;
  };

  for (std::size_t k = lower.size() - 1; k > 0; --k)
  {
    const auto &a = c[lower[k]];
    const auto &b = c[lower[k - 1]];
    Point pa, pb;
    double nx, nz;
    CircleTangent(a, b, false, pa, pb, nx, nz);
    appendArc(a, std::atan2(nz, nx));
    pts.push_back(pb);
  }

  for (std::size_t k = 0; k + 1 < upper.size(); ++k)
  {
    const auto &a = c[upper[k]];
    const auto &b = c[upper[k + 1]];
    Point pa, pb;
    double nx, nz;
    CircleTangent(a, b, true, pa, pb, nx, nz);
    appendArc(a, std::atan2(nz, nx));
    pts.push_back(pb);
  }

  const auto &rightUpper = c[upper.back()];
  appendArc(rightUpper, -0.5 * kPi - 2.0 * kPi);

  return pts;
}

}  // namespace

int main(int argc, char **argv)
{
  if (argc < 2)
  {
    std::fprintf(stderr,
                 "usage: %s <output.dae> [--clear-circles]"
                 " [--circle x,z,r]... [--half-width w]"
                 " [--thickness t] [--label name]\n",
                 argv[0]);
    return 1;
  }

  for (int i = 2; i < argc; ++i)
  {
    const std::string arg = argv[i];
    auto needValue = [&](const char *what) -> const char *
    {
      if (i + 1 >= argc)
      {
        std::fprintf(stderr, "belt_band_generator: %s needs a value\n", what);
        std::exit(1);
      }
      return argv[++i];
    };
    if (arg == "--clear-circles")
    {
      gCircles.clear();
    }
    else if (arg == "--circle")
    {
      const std::string v = needValue("--circle");
      double x = 0.0;
      double z = 0.0;
      double r = 0.0;
      if (std::sscanf(v.c_str(), "%lf,%lf,%lf", &x, &z, &r) != 3 || r <= 0.0)
      {
        std::fprintf(stderr, "belt_band_generator: bad --circle '%s'"
                             " (expected x,z,r)\n", v.c_str());
        return 1;
      }
      gCircles.push_back({x, z, r});
    }
    else if (arg == "--half-width")
    {
      gHalfWidth = std::atof(needValue("--half-width"));
    }
    else if (arg == "--thickness")
    {
      gThickness = std::atof(needValue("--thickness"));
    }
    else if (arg == "--label")
    {
      gLabel = needValue("--label");
    }
    else if (arg == "--polygon")
    {
      const std::string v = needValue("--polygon");
      if (!ParsePolygon(v, gPolygon))
      {
        std::fprintf(stderr, "belt_band_generator: bad --polygon '%s'"
                             " (expected \"x,z x,z ...\" with >= 3 points)\n",
                     v.c_str());
        return 1;
      }
    }
    else
    {
      std::fprintf(stderr, "belt_band_generator: unknown option '%s'\n",
                   arg.c_str());
      return 1;
    }
  }

  if (gPolygon.empty() && gCircles.size() < 2)
  {
    std::fprintf(stderr, "belt_band_generator: need >= 2 circles or a"
                         " polygon\n");
    return 1;
  }
  if (gHalfWidth <= 0.0 || gThickness <= 0.0)
  {
    std::fprintf(stderr, "belt_band_generator: width and thickness must be"
                         " positive\n");
    return 1;
  }

  const auto loop = gPolygon.empty() ? LoopPolygon() : gPolygon;
  if (loop.size() < 3)
  {
    std::fprintf(stderr, "belt_band_generator: loop generation failed\n");
    return 1;
  }

  // Polar center used for the inward offset of the inner ring and for
  // orienting the segment normals.
  double cx = 0.0;
  double cz = 0.0;
  if (gPolygon.empty())
  {
    for (const auto &circle : gCircles)
    {
      cx += circle.x;
      cz += circle.z;
    }
    cx /= static_cast<double>(gCircles.size());
    cz /= static_cast<double>(gCircles.size());
  }
  else
  {
    for (const auto &p : gPolygon)
    {
      cx += p.x;
      cz += p.z;
    }
    cx /= static_cast<double>(gPolygon.size());
    cz /= static_cast<double>(gPolygon.size());
  }

  // Corner vertex positions, indexed 0-based:
  // outer[i] @ +y : 4*i + 0, outer[i] @ -y : 4*i + 1,
  // inner[i] @ +y : 4*i + 2, inner[i] @ -y : 4*i + 3.
  const std::size_t n = loop.size();

  // Outward in-plane normal of every loop segment, oriented away from
  // the polar centre.
  std::vector<double> segNx(n);
  std::vector<double> segNz(n);
  for (std::size_t i = 0; i < n; ++i)
  {
    const std::size_t j = (i + 1) % n;
    double nX = loop[j].z - loop[i].z;
    double nZ = -(loop[j].x - loop[i].x);
    const double len = std::hypot(nX, nZ);
    if (len > 1e-9)
    {
      nX /= len;
      nZ /= len;
    }
    if (nX * (loop[i].x - cx) + nZ * (loop[i].z - cz) < 0.0)
    {
      nX = -nX;
      nZ = -nZ;
    }
    segNx[i] = nX;
    segNz[i] = nZ;
  }

  std::vector<double> vx(4 * n);
  std::vector<double> vy(4 * n);
  std::vector<double> vz(4 * n);
  for (std::size_t i = 0; i < n; ++i)
  {
    const auto &p = loop[i];
    // Inner face at a constant *perpendicular* distance: walk in along
    // the bisector of the two segments meeting here, scaled by
    // 1/cos(half angle) so the faces stay gThickness away from the outer
    // surface. Offsetting radially from the centroid (what this did)
    // gives a band whose thickness varies with the surface angle: it
    // bulges along the straight runs and pinches where the belt wraps a
    // wheel, which shows up as a fold in the side wall right where the
    // loop stops being curved.
    double bx = segNx[(i + n - 1) % n] + segNx[i];
    double bz = segNz[(i + n - 1) % n] + segNz[i];
    const double bl = std::hypot(bx, bz);
    double ix;
    double iz;
    if (bl > 1e-9)
    {
      bx /= bl;
      bz /= bl;
      const double cosHalf = std::max(bx * segNx[i] + bz * segNz[i], 0.25);
      const double d = gThickness / cosHalf;
      ix = p.x - d * bx;
      iz = p.z - d * bz;
    }
    else
    {
      ix = p.x - gThickness * segNx[i];
      iz = p.z - gThickness * segNz[i];
    }
    vx[4 * i + 0] = p.x;  vy[4 * i + 0] = gHalfWidth;  vz[4 * i + 0] = p.z;
    vx[4 * i + 1] = p.x;  vy[4 * i + 1] = -gHalfWidth; vz[4 * i + 1] = p.z;
    vx[4 * i + 2] = ix;   vy[4 * i + 2] = gHalfWidth;  vz[4 * i + 2] = iz;
    vx[4 * i + 3] = ix;   vy[4 * i + 3] = -gHalfWidth; vz[4 * i + 3] = iz;
  }

  auto oyp = [&](std::size_t i) { return 4 * (i % n) + 0; };
  auto oym = [&](std::size_t i) { return 4 * (i % n) + 1; };
  auto iyp = [&](std::size_t i) { return 4 * (i % n) + 2; };
  auto iym = [&](std::size_t i) { return 4 * (i % n) + 3; };

  // Outward in-plane normal of every loop segment, oriented away from
  // the polar centre. The shaded normals are *smoothed along the loop*
  // (see below): a flat per-face normal makes the band look faceted and
  // puts a hard shading break wherever the belt stops wrapping a wheel
  // and runs straight - on this model right between the drive wheel and
  // the front roller, where the eye reads it as a corner in the belt.
  struct TriVert
  {
    double x;
    double y;
    double z;
    double nx;
    double ny;
    double nz;
  };
  std::vector<TriVert> verts;

  // Vertex normal of the strip: mean of the two segments meeting at the
  // point. Smooth along the loop, hard across the belt's edges (the side
  // walls keep their own +/-y normals), so the band shades as one
  // continuous surface.
  std::vector<double> smNx(n);
  std::vector<double> smNz(n);
  for (std::size_t i = 0; i < n; ++i)
  {
    double ax = segNx[(i + n - 1) % n] + segNx[i];
    double az = segNz[(i + n - 1) % n] + segNz[i];
    const double len = std::hypot(ax, az);
    if (len > 1e-9)
    {
      ax /= len;
      az /= len;
    }
    else
    {
      ax = segNx[i];
      az = segNz[i];
    }
    smNx[i] = ax;
    smNz[i] = az;
  }

  for (std::size_t i = 0; i < n; ++i)
  {
    const std::size_t j = (i + 1) % n;
    const double nX = segNx[i];
    const double nZ = segNz[i];

    const std::size_t q[4][4] = {
      {oyp(i), oym(i), oym(j), oyp(j)},   // outer surface
      {iyp(i), iyp(j), iym(j), iym(i)},   // inner surface
      {oyp(i), oyp(j), iyp(j), iyp(i)},   // side wall +y
      {oym(i), iym(i), iym(j), oym(j)},   // side wall -y
    };
    const double normals[4][3] = {
      {nX, 0.0, nZ}, {-nX, 0.0, -nZ}, {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0},
    };

    for (std::size_t f = 0; f < 4; ++f)
    {
    // Both triangles of the quad, wound so that the geometric normal
    // agrees with the face normal. The loop can be traversed either way
    // round (the circle hull and an explicit <polygon> do not necessarily
    // agree), and a wrong winding makes the band inside-out: back-face
    // culling then drops the outer surface and the track looks
    // transparent, with the moulded track showing through it.
    const std::size_t quad[4] = {q[f][0], q[f][1], q[f][2], q[f][3]};
    const std::size_t tris[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto &t : tris)
    {
      std::size_t ids[3] = {
        quad[t[0]] % (4 * n), quad[t[1]] % (4 * n), quad[t[2]] % (4 * n)};
      const double ax = vx[ids[1]] - vx[ids[0]];
      const double ay = vy[ids[1]] - vy[ids[0]];
      const double az = vz[ids[1]] - vz[ids[0]];
      const double bx = vx[ids[2]] - vx[ids[0]];
      const double by = vy[ids[2]] - vy[ids[0]];
      const double bz = vz[ids[2]] - vz[ids[0]];
      const double gx = ay * bz - az * by;
      const double gy = az * bx - ax * bz;
      const double gz = ax * by - ay * bx;
      if (gx * normals[f][0] + gy * normals[f][1] + gz * normals[f][2] < 0.0)
      {
        const std::size_t tmp = ids[1];
        ids[1] = ids[2];
        ids[2] = tmp;
      }
      for (std::size_t v = 0; v < 3; ++v)
      {
        const std::size_t li = ids[v] / 4;
        double vnx = 0.0;
        double vny = 0.0;
        double vnz = 0.0;
        if (f == 0)
        {
          vnx = smNx[li];
          vnz = smNz[li];
        }
        else if (f == 1)
        {
          vnx = -smNx[li];
          vnz = -smNz[li];
        }
        else
        {
          vny = (f == 2) ? 1.0 : -1.0;
        }
        verts.push_back({vx[ids[v]], vy[ids[v]], vz[ids[v]], vnx, vny, vnz});
      }
    }
    }
  }

  const std::size_t triCount = verts.size() / 3;
  const std::size_t vertCount = verts.size();

  FILE *out = std::fopen(argv[1], "w");
  if (out == nullptr)
  {
    std::perror("belt_band_generator: fopen");
    return 1;
  }

  std::fprintf(out, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
  std::fprintf(out, "<!-- Generated continuous %s track band. Do not"
                    " edit. -->\n", gLabel.c_str());
  std::fprintf(out, "<COLLADA xmlns=\"http://www.collada.org/2005/11/"
                    "COLLADASchema\" version=\"1.4.1\">\n");
  std::fprintf(out, "  <asset>\n");
  std::fprintf(out, "    <unit name=\"meter\" meter=\"1\"/>\n");
  std::fprintf(out, "    <up_axis>Z_UP</up_axis>\n");
  std::fprintf(out, "  </asset>\n");
  std::fprintf(out, "  <library_effects>\n");
  std::fprintf(out, "    <effect id=\"band-effect\">\n");
  std::fprintf(out, "      <profile_COMMON>\n");
  std::fprintf(out, "        <technique sid=\"common\">\n");
  std::fprintf(out, "          <lambert>\n");
  std::fprintf(out, "            <ambient>\n");
  std::fprintf(out, "              <color>0.05 0.05 0.05 1</color>\n");
  std::fprintf(out, "            </ambient>\n");
  std::fprintf(out, "            <diffuse>\n");
  std::fprintf(out, "              <color>0.05 0.05 0.05 1</color>\n");
  std::fprintf(out, "            </diffuse>\n");
  std::fprintf(out, "          </lambert>\n");
  std::fprintf(out, "        </technique>\n");
  std::fprintf(out, "      </profile_COMMON>\n");
  std::fprintf(out, "    </effect>\n");
  std::fprintf(out, "  </library_effects>\n");
  std::fprintf(out, "  <library_materials>\n");
  std::fprintf(out, "    <material id=\"band-material\" name=\"black\">\n");
  std::fprintf(out, "      <instance_effect url=\"#band-effect\"/>\n");
  std::fprintf(out, "    </material>\n");
  std::fprintf(out, "  </library_materials>\n");
  std::fprintf(out, "  <library_geometries>\n");
  std::fprintf(out, "    <geometry id=\"band-geometry\" name=\"band\">\n");
  std::fprintf(out, "      <mesh>\n");
  std::fprintf(out, "        <source id=\"band-positions\">\n");
  std::fprintf(out, "          <float_array id=\"band-positions-array\""
                    " count=\"%zu\">\n", 3 * vertCount);
  for (std::size_t i = 0; i < vertCount; ++i)
  {
    std::fprintf(out, "%.6f %.6f %.6f%s", verts[i].x, verts[i].y,
                 verts[i].z, ((i % 2) == 1) ? "\n" : " ");
  }
  std::fprintf(out, "          </float_array>\n");
  std::fprintf(out, "          <technique_common>\n");
  std::fprintf(out, "            <accessor source=\"#band-positions-array\""
                    " count=\"%zu\" stride=\"3\">\n", vertCount);
  std::fprintf(out, "              <param name=\"X\" type=\"float\"/>\n");
  std::fprintf(out, "              <param name=\"Y\" type=\"float\"/>\n");
  std::fprintf(out, "              <param name=\"Z\" type=\"float\"/>\n");
  std::fprintf(out, "            </accessor>\n");
  std::fprintf(out, "          </technique_common>\n");
  std::fprintf(out, "        </source>\n");
  std::fprintf(out, "        <source id=\"band-normals\">\n");
  std::fprintf(out, "          <float_array id=\"band-normals-array\""
                    " count=\"%zu\">\n", 3 * vertCount);
  for (std::size_t i = 0; i < vertCount; ++i)
  {
    std::fprintf(out, "%.6f %.6f %.6f%s", verts[i].nx, verts[i].ny,
                 verts[i].nz, ((i % 2) == 1) ? "\n" : " ");
  }
  std::fprintf(out, "          </float_array>\n");
  std::fprintf(out, "          <technique_common>\n");
  std::fprintf(out, "            <accessor source=\"#band-normals-array\""
                    " count=\"%zu\" stride=\"3\">\n", vertCount);
  std::fprintf(out, "              <param name=\"X\" type=\"float\"/>\n");
  std::fprintf(out, "              <param name=\"Y\" type=\"float\"/>\n");
  std::fprintf(out, "              <param name=\"Z\" type=\"float\"/>\n");
  std::fprintf(out, "            </accessor>\n");
  std::fprintf(out, "          </technique_common>\n");
  std::fprintf(out, "        </source>\n");
  std::fprintf(out, "        <vertices id=\"band-vertices\">\n");
  std::fprintf(out, "          <input semantic=\"POSITION\""
                    " source=\"#band-positions\"/>\n");
  std::fprintf(out, "        </vertices>\n");
  std::fprintf(out, "        <triangles material=\"band-material-sym\""
                    " count=\"%zu\">\n", triCount);
  std::fprintf(out, "          <input semantic=\"VERTEX\""
                    " source=\"#band-vertices\" offset=\"0\"/>\n");
  std::fprintf(out, "          <input semantic=\"NORMAL\""
                    " source=\"#band-normals\" offset=\"1\"/>\n");
  std::fprintf(out, "          <p>\n");
  for (std::size_t t = 0; t < triCount; ++t)
  {
    std::fprintf(out, "%zu %zu %zu %zu %zu %zu\n",
                 3 * t, 3 * t, 3 * t + 1, 3 * t + 1,
                 3 * t + 2, 3 * t + 2);
  }
  std::fprintf(out, "          </p>\n");
  std::fprintf(out, "        </triangles>\n");
  std::fprintf(out, "      </mesh>\n");
  std::fprintf(out, "    </geometry>\n");
  std::fprintf(out, "  </library_geometries>\n");
  std::fprintf(out, "  <library_visual_scenes>\n");
  std::fprintf(out, "    <visual_scene id=\"band-scene\">\n");
  std::fprintf(out, "      <node id=\"band-node\" name=\"band\">\n");
  std::fprintf(out, "        <instance_geometry url=\"#band-geometry\">\n");
  std::fprintf(out, "          <bind_material>\n");
  std::fprintf(out, "            <technique_common>\n");
  std::fprintf(out, "              <instance_material"
                    " symbol=\"band-material-sym\""
                    " target=\"#band-material\"/>\n");
  std::fprintf(out, "            </technique_common>\n");
  std::fprintf(out, "          </bind_material>\n");
  std::fprintf(out, "        </instance_geometry>\n");
  std::fprintf(out, "      </node>\n");
  std::fprintf(out, "    </visual_scene>\n");
  std::fprintf(out, "  </library_visual_scenes>\n");
  std::fprintf(out, "  <scene>\n");
  std::fprintf(out, "    <instance_visual_scene url=\"#band-scene\"/>\n");
  std::fprintf(out, "  </scene>\n");
  std::fprintf(out, "</COLLADA>\n");

  std::fclose(out);
  std::fprintf(stderr, "belt_band_generator: wrote %s (%zu loop points,"
                       " %zu triangles)\n", argv[1], n, triCount);
  return 0;
}
