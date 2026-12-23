// codegenPathPlanner_mex: free replacement for the Windows MEX file of the same name.
//
// Own implementation (no MathWorks code) of hybrid-state A* [Dolgov et al., 2008]
// with Reeds-Shepp expansions [Reeds and Shepp, 1990], following the call sequence
// in utils/codegenPathPlanner.m and the public documentation of plannerHybridAStar.
// The documented defaults are used: turning radius 2 m, primitives of 2 m, five
// curvatures, forward cost 1, reverse cost 3, an analytic expansion every 5
// iterations, output poses every 1 m. Validation distance 0.01 m, as in the .m file.
//
//   path = codegenPathPlanner_mex (map, start, goal, inflation)
//   map: occupancy matrix, row 1 = top (largest y), cells of 1 m
//   start, goal: [x y theta];  path: n x 3 poses, 0 x 3 when there is no path

#include <octave/oct.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace
{
const double kPi = 3.14159265358979323846;
const double kInf = std::numeric_limits<double>::infinity ();
const double kRadius = 2.0, kPrimitive = 2.0, kReverseCost = 3.0;
const double kCheckStep = 0.01, kOutputStep = 1.0;
const int kExpansionInterval = 5, kHeadings = 72;

struct Pose { double x, y, th; };

// Curvature sign (+1 left, -1 right, 0 straight; fractions allowed) and signed length in m.
struct Segment { double turn, length; };
typedef std::vector<Segment> Path;

double wrap (double a) { return std::remainder (a, 2.0 * kPi); }

Pose advance (const Pose& p, double turn, double s)
{
  if (turn == 0.0)
    return {p.x + s * std::cos (p.th), p.y + s * std::sin (p.th), p.th};
  const double r = kRadius / turn, th = p.th + s / r;
  return {p.x + r * (std::sin (th) - std::sin (p.th)),
          p.y - r * (std::cos (th) - std::cos (p.th)), th};
}

class Grid
{
public:
  Grid (const Matrix& map, double inflation)
    : m_nx (map.cols ()), m_ny (map.rows ()), m_occ (m_nx * m_ny, 0)
  {
    const int reach = static_cast<int> (std::ceil (inflation));
    for (int iy = 0; iy < m_ny; iy++)
      for (int ix = 0; ix < m_nx; ix++)
        if (map(m_ny - 1 - iy, ix) != 0.0)
          mark (ix, iy, reach);
  }

  int index (double x, double y) const
  {
    const int ix = std::max (0, static_cast<int> (std::ceil (x)) - 1);
    const int iy = std::max (0, static_cast<int> (std::ceil (y)) - 1);
    return (x < 0 || y < 0 || ix >= m_nx || iy >= m_ny) ? -1 : iy * m_nx + ix;
  }

  bool is_free (const Pose& p) const
  {
    const int i = index (p.x, p.y);
    return i >= 0 && ! m_occ[i];
  }

  bool is_free (Pose p, const Segment& s) const
  {
    const int n = static_cast<int> (std::ceil (std::fabs (s.length) / kCheckStep));
    for (int i = 1; i <= n; i++)
      if (! is_free (advance (p, s.turn, s.length * i / n)))
        return false;
    return true;
  }

  int size () const { return m_nx * m_ny; }

  // Length of the shortest 8-connected path from every cell to the goal cell.
  std::vector<double> distances (int goal) const
  {
    typedef std::pair<double, int> Item;
    std::vector<double> dist (size (), kInf);
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    dist[goal] = 0.0;
    open.push (Item (0.0, goal));
    while (! open.empty ())
      {
        const Item top = open.top ();
        open.pop ();
        if (top.first > dist[top.second])
          continue;
        const int cx = top.second % m_nx, cy = top.second / m_nx;
        for (int dy = -1; dy <= 1; dy++)
          for (int dx = -1; dx <= 1; dx++)
            {
              const int x = cx + dx, y = cy + dy;
              if (x < 0 || y < 0 || x >= m_nx || y >= m_ny || m_occ[y * m_nx + x])
                continue;
              const double d = top.first + std::hypot (dx, dy);
              if (d < dist[y * m_nx + x])
                {
                  dist[y * m_nx + x] = d;
                  open.push (Item (d, y * m_nx + x));
                }
            }
      }
    return dist;
  }

private:
  void mark (int cx, int cy, int reach)
  {
    for (int dy = -reach; dy <= reach; dy++)
      for (int dx = -reach; dx <= reach; dx++)
        {
          const int x = cx + dx, y = cy + dy;
          if (dx * dx + dy * dy <= reach * reach && x >= 0 && y >= 0 && x < m_nx && y < m_ny)
            m_occ[y * m_nx + x] = 1;
        }
  }

  int m_nx, m_ny;
  std::vector<char> m_occ;
};

// Shortest Reeds-Shepp word (reverse motion weighted by kReverseCost).
class ReedsShepp
{
public:
  ReedsShepp (const Pose& a, const Pose& b) : m_cost (kInf)
  {
    const double dx = (b.x - a.x) / kRadius, dy = (b.y - a.y) / kRadius;
    const double c = std::cos (a.th), s = std::sin (a.th);
    m_goal = {c * dx + s * dy, -s * dx + c * dy, wrap (b.th - a.th)};
    // Symmetries of the problem: time flip, reflection, and the path driven backwards.
    for (int k = 0; k < 8; k++)
      {
        m_flip = (k & 1) ? -1.0 : 1.0;
        m_mirror = (k & 2) ? -1.0 : 1.0;
        m_backwards = (k & 4) != 0;
        Pose g = m_goal;
        if (m_backwards)
          g = {m_goal.x * std::cos (m_goal.th) + m_goal.y * std::sin (m_goal.th),
               m_goal.x * std::sin (m_goal.th) - m_goal.y * std::cos (m_goal.th), m_goal.th};
        words (g.x * m_flip, g.y * m_mirror, g.th * m_flip * m_mirror);
      }
  }

  const Path& path () const { return m_best; }

  double length () const
  {
    double sum = 0.0;
    for (const Segment& s : m_best)
      sum += std::fabs (s.length);
    return m_best.empty () && m_cost == kInf ? kInf : sum;
  }

private:
  void words (double x, double y, double phi)
  {
    const double sp = std::sin (phi), cp = std::cos (phi), quarter = kPi / 2.0;
    const double xa = x - sp, ya = y - 1.0 + cp, ra = std::hypot (xa, ya), ta = std::atan2 (ya, xa);
    const double xb = x + sp, yb = y - 1.0 - cp, rb = std::hypot (xb, yb), tb = std::atan2 (yb, xb);

    keep ({{1, ta}, {0, ra}, {1, wrap (phi - ta)}});                       // L S L
    if (rb >= 2.0)
      {
        const double u = std::sqrt (rb * rb - 4.0), t = wrap (tb + std::atan2 (2.0, u));
        keep ({{1, t}, {0, u}, {-1, wrap (t - phi)}});                     // L S R
      }
    if (ra <= 4.0)
      {
        const double u = -2.0 * std::asin (ra / 4.0), t = wrap (ta + u / 2.0 + kPi);
        keep ({{1, t}, {-1, u}, {1, wrap (phi - t + u)}});                 // L R L
      }
    const double rho1 = (2.0 + rb) / 4.0, rho2 = (20.0 - rb * rb) / 16.0;
    if (rho1 <= 1.0)
      four_arcs (std::acos (rho1), -std::acos (rho1), xb, yb, phi);
    if (rho2 >= 0.0 && rho2 <= 1.0)
      four_arcs (-std::acos (rho2), -std::acos (rho2), xb, yb, phi);
    if (ra >= 2.0)
      {
        const double r = std::sqrt (ra * ra - 4.0), t = wrap (ta + std::atan2 (r, -2.0));
        keep ({{1, t}, {-1, -quarter}, {0, 2.0 - r}, {1, wrap (phi - quarter - t)}});
      }
    if (rb >= 2.0)
      {
        const double t = std::atan2 (xb, -yb);
        keep ({{1, t}, {-1, -quarter}, {0, 2.0 - rb}, {-1, wrap (t + quarter - phi)}});
        const double u = 4.0 - std::sqrt (rb * rb - 4.0);
        const double t5 = std::atan2 ((4.0 - u) * xb - 2.0 * yb, -2.0 * xb + (u - 4.0) * yb);
        keep ({{1, t5}, {-1, -quarter}, {0, u}, {1, -quarter}, {-1, wrap (t5 - phi)}});
      }
  }

  void four_arcs (double u, double v, double x, double y, double phi)
  {
    const double d = wrap (u - v), a = std::sin (u) - std::sin (d);
    const double b = std::cos (u) - std::cos (d) - 1.0;
    double t = std::atan2 (y * a - x * b, x * a + y * b);
    if (2.0 * (std::cos (d) - std::cos (v) - std::cos (u)) + 3.0 < 0.0)
      t = wrap (t + kPi);
    keep ({{1, t}, {-1, u}, {1, v}, {-1, wrap (t - u + v - phi)}});
  }

  // Undo the symmetry, keep the word if it reaches the goal and is the cheapest so far.
  void keep (Path p)
  {
    if (m_backwards)
      std::reverse (p.begin (), p.end ());
    double cost = 0.0;
    Pose end = {0.0, 0.0, 0.0};
    for (Segment& s : p)
      {
        s.turn *= m_mirror;
        s.length *= m_flip * kRadius;
        cost += s.length < 0 ? -kReverseCost * s.length : s.length;
        end = advance (end, s.turn, s.length);
      }
    const double miss = std::hypot (end.x / kRadius - m_goal.x, end.y / kRadius - m_goal.y)
                        + std::fabs (wrap (end.th - m_goal.th));
    if (cost < m_cost && miss < 1e-6)
      {
        m_cost = cost;
        m_best = p;
      }
  }

  Pose m_goal;
  double m_flip, m_mirror, m_cost;
  bool m_backwards;
  Path m_best;
};

struct Node { Pose pose; double g; int parent; Segment move; };

Path search (const Grid& grid, const Pose& start, const Pose& goal)
{
  typedef std::pair<double, int> Item;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  const std::vector<double> dist = grid.distances (grid.index (goal.x, goal.y));
  std::vector<char> closed (grid.size () * kHeadings * 2, 0);
  std::vector<Node> nodes;
  int iteration = 0;

  nodes.push_back ({start, 0.0, -1, {0.0, 0.0}});
  open.push (Item (0.0, 0));
  while (! open.empty ())
    {
      const int id = open.top ().second;
      open.pop ();
      const Node node = nodes[id];
      const int heading = static_cast<int> (std::floor ((wrap (node.pose.th) + kPi) / (2.0 * kPi) * kHeadings)) % kHeadings;
      const int key = (grid.index (node.pose.x, node.pose.y) * kHeadings + heading) * 2 + (node.move.length < 0);
      if (closed[key])
        continue;
      closed[key] = 1;

      if (iteration++ % kExpansionInterval == 0)
        {
          const ReedsShepp shot (node.pose, goal);
          Pose p = node.pose;
          bool valid = shot.length () < kInf;
          for (size_t i = 0; valid && i < shot.path ().size (); i++)
            {
              valid = grid.is_free (p, shot.path ()[i]);
              p = advance (p, shot.path ()[i].turn, shot.path ()[i].length);
            }
          if (valid)
            {
              Path result;
              for (int i = id; nodes[i].parent >= 0; i = nodes[i].parent)
                result.push_back (nodes[i].move);
              std::reverse (result.begin (), result.end ());
              result.insert (result.end (), shot.path ().begin (), shot.path ().end ());
              return result;
            }
        }

      for (int direction = 1; direction >= -1; direction -= 2)
        for (int k = -2; k <= 2; k++)
          {
            const Segment move = {k / 2.0, direction * kPrimitive};
            if (! grid.is_free (node.pose, move))
              continue;
            const Pose next = advance (node.pose, move.turn, move.length);
            const double h = std::max (dist[grid.index (next.x, next.y)], ReedsShepp (next, goal).length ());
            if (h == kInf)
              continue;
            const double g = node.g + kPrimitive * (direction > 0 ? 1.0 : kReverseCost);
            nodes.push_back ({next, g, id, move});
            open.push (Item (g + h, static_cast<int> (nodes.size ()) - 1));
          }
    }
  return Path ();
}
}

DEFUN_DLD (codegenPathPlanner_mex, args, , "path = codegenPathPlanner_mex (map, start, goal, inflation)")
{
  if (args.length () != 4)
    print_usage ();
  const Matrix map = args(0).matrix_value ();
  const RowVector s = args(1).row_vector_value (), g = args(2).row_vector_value ();
  const Grid grid (map, args(3).double_value ());
  const Pose start = {s(0), s(1), s(2)}, goal = {g(0), g(1), g(2)};
  if (! grid.is_free (start) || ! grid.is_free (goal))
    error ("codegenPathPlanner_mex: start or goal is occupied or outside the map");

  const Path path = search (grid, start, goal);
  if (path.empty ())
    return ovl (Matrix (0, 3));

  std::vector<Pose> poses (1, start);
  Pose p = start;
  double left = kOutputStep;
  for (const Segment& seg : path)
    {
      const double length = std::fabs (seg.length), sign = seg.length < 0 ? -1.0 : 1.0;
      double at = left;
      for (; at < length; at += kOutputStep)
        poses.push_back (advance (p, seg.turn, sign * at));
      left = at - length;
      p = advance (p, seg.turn, seg.length);
    }
  poses.push_back (goal);

  Matrix out (poses.size (), 3);
  for (size_t i = 0; i < poses.size (); i++)
    {
      out(i, 0) = poses[i].x;
      out(i, 1) = poses[i].y;
      out(i, 2) = wrap (poses[i].th);
    }
  return ovl (out);
}
