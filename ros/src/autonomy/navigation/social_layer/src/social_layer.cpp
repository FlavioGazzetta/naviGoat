// A Nav2 costmap layer that puts the people around the robot on the costmap, with social rules between them.
//
// People come from people_node.py on /people. At every costmap update, this layer draws three rules:
//   1. personCost(): each person is an obstacle, with a personal space around them that fades out, and reaches
//      further ahead of someone walking. Around someone walking there's a wide disc at 253, just under lethal.
//   2. groupCost(): two people closer than group_distance are together, and the space between them is expensive,
//      so the robot goes around them when it can.
//   3. predictionCost(): a strip along where each walker will be in the next prediction_time seconds.
//
// Only the people themselves are lethal (254). The other costs stay below that: they make a path more expensive but
// never block it. That is how "avoid it if possible" is written in a costmap. The walkers' disc and strip are 253
// (cyan in RViz), the most there is under lethal: the planner won't put the robot's centre on it, and MPPI keeps
// right out of it. But 253 doesn't make Nav2 plan again: its path check (IsPathValid) only looks for lethal under
// the robot's outline along the path. So in the planner's costmap the strip gets a thin lethal line down its middle
// (prediction_line), and nothing 253 or more is ever painted under the robot itself.
//
// The parameters are read again at every update, so they can be changed while running:
//   ros2 param set /global_costmap/global_costmap social_layer.group_cost 0
//
// To add a rule: write a function like groupCost() that gives the cost at one point, and paint() it in updateCosts().

// how a costmap works: it's a grid of cells (5 cm each for us), and each cell has a cost from 0 (free) to
// 254 (lethal = an obstacle). Nav2's planner looks for the cheapest path through it. the costmap is made of layers
// stacked on top of each other: the map, the obstacles, our people, then the inflation around everything.
// every layer gets two calls per update: updateBounds() ("which part of the map do you want to change?") and then
// updateCosts() ("ok, draw it").

#include <algorithm>  // std::min, std::max, std::clamp
#include <cmath>  // std::hypot (a length from x and y), std::atan2, std::cos, std::sin
#include <functional>  // std::function, so paint() can take any cost function
#include <mutex>  // std::mutex, because two threads touch latest_
#include <string>
#include <utility>  // std::pair
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"  // the special costs: LETHAL_OBSTACLE (254), NO_INFORMATION (255)
#include "nav2_costmap_2d/layer.hpp"  // the base class every costmap layer comes from
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "navigoat_msgs/msg/people.hpp"  // our own People message
#include "pluginlib/class_list_macros.hpp"  // for PLUGINLIB_EXPORT_CLASS at the bottom
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace social_layer
{

// one person. the global costmap is in the map frame and the local one in the odom frame, so we always convert the
// people into whichever frame the costmap uses (see currentPeople)
struct Person
{
  double x, y, vx, vy;  // in the costmap's frame
};

// A box in metres that grows to hold whatever is added to it.
// we use it to tell Nav2 which part of the costmap we're changing, so it only redraws that part
struct Box
{
  // it starts "inside out" (min bigger than max), which means empty until something gets added
  double min_x = 1e9, min_y = 1e9, max_x = -1e9, max_y = -1e9;
  void add(double x0, double y0, double x1, double y1)
  {
    min_x = std::min(min_x, x0); min_y = std::min(min_y, y0);
    max_x = std::max(max_x, x1); max_y = std::max(max_y, y1);
  }
  bool empty() const {return min_x > max_x;}
};

// our layer. Nav2 creates it from the plugin name in the yaml config ("social_layer::SocialLayer")
class SocialLayer : public nav2_costmap_2d::Layer
{
public:
  // called once, when the costmap starts
  void onInitialize() override
  {
    // The parameters and their defaults. The costs are whole numbers, 0 to 252.
    // (in ROS they get the layer's name in front: e.g. "social_layer.group_cost" on the costmap node)
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("people_topic", rclcpp::ParameterValue(std::string("/people")));
    declareParameter("people_timeout", rclcpp::ParameterValue(1.0));   // s without /people before everyone is cleared
    declareParameter("ignore_radius", rclcpp::ParameterValue(0.6));    // m: people this close to the robot are left out
    declareParameter("person_radius", rclcpp::ParameterValue(0.3));    // m: the person, lethal
    declareParameter("walker_core", rclcpp::ParameterValue(0.85));     // m: someone walking, 253 out to here
    declareParameter("personal_space", rclcpp::ParameterValue(1.3));   // m: where their cost has faded to 0
    declareParameter("personal_space_cost", rclcpp::ParameterValue(200));
    declareParameter("motion_stretch", rclcpp::ParameterValue(1.0));   // m more space ahead of a walker, per m/s
    declareParameter("min_speed", rclcpp::ParameterValue(0.25));       // m/s: anyone slower is standing
    declareParameter("group_distance", rclcpp::ParameterValue(2.2));   // m: closer than this, two people are together
    declareParameter("group_cost", rclcpp::ParameterValue(252));       // the most that isn't a wall
    declareParameter("prediction_time", rclcpp::ParameterValue(2.0));  // s ahead a walker's path is predicted
    declareParameter("prediction_width", rclcpp::ParameterValue(1.0)); // m: width of that path
    declareParameter("prediction_cost", rclcpp::ParameterValue(253));  // 253 = cyan, the most under lethal
    declareParameter("prediction_line", rclcpp::ParameterValue(false));  // lethal line down the strip's middle
    declareParameter("prediction_line_width", rclcpp::ParameterValue(0.15));  // m: how wide that line is
    readParameters();

    // subscribe to /people. the callback only keeps the latest message: the drawing happens later, in updateCosts
    auto node = node_.lock();  // node_ is the costmap's node. it's a "weak" pointer, lock() gives a usable one
    std::string topic = node->get_parameter(name_ + ".people_topic").as_string();
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;  // handled by the costmap's own thread
    sub_ = node->create_subscription<navigoat_msgs::msg::People>(
      topic, 10, [this](navigoat_msgs::msg::People::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);  // locked, so updateBounds can't read it at the same moment
        latest_ = msg;
      }, options);
    current_ = true;  // tells Nav2 this layer is ready
    RCLCPP_INFO(logger_, "%s: people from %s", name_.c_str(), topic.c_str());
  }

  // Say which part of the costmap to update: where people are now, and where they were last time, so the costs
  // they left behind are cleared.
  // (Nav2 calls this for every layer at every update: once a second for the global costmap, 5 times for the local)
  void updateBounds(
    double robot_x, double robot_y, double /*robot_yaw*/,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    readParameters();  // picks up any `ros2 param set` done since last time
    robot_x_ = robot_x;  // kept for paint(), which keeps the robot's own cells under 253
    robot_y_ = robot_y;
    people_ = currentPeople(robot_x, robot_y);
    // find the groups: every pair of people closer than group_distance
    groups_.clear();
    for (size_t a = 0; a < people_.size(); ++a) {
      for (size_t b = a + 1; b < people_.size(); ++b) {  // b starts after a, so each pair is checked only once
        if (std::hypot(people_[a].x - people_[b].x, people_[a].y - people_[b].y) <= group_distance_) {
          groups_.push_back({people_[a], people_[b]});
        }
      }
    }

    // the box around everything we're going to draw: each person's space, the space between each group, and where
    // the walkers are going
    Box now;
    for (const Person & p : people_) {
      double r = reach(p);
      now.add(p.x - r, p.y - r, p.x + r, p.y + r);
      Box ahead = predictionBox(p);
      if (!ahead.empty()) {
        now.add(ahead.min_x, ahead.min_y, ahead.max_x, ahead.max_y);
      }
    }
    for (const auto & group : groups_) {
      Box between = groupBox(group.first, group.second);
      now.add(between.min_x, between.min_y, between.max_x, between.max_y);
    }
    // make Nav2's update area big enough for both boxes. min_x... are pointers so we can change Nav2's values
    for (const Box & box : {last_, now}) {
      if (!box.empty()) {
        *min_x = std::min(*min_x, box.min_x); *min_y = std::min(*min_y, box.min_y);
        *max_x = std::max(*max_x, box.max_x); *max_y = std::max(*max_y, box.max_y);
      }
    }
    last_ = now;  // remember it for the next update
  }

  // draw the three rules into the costmap (`grid`). min_i..max_j is the part being updated, counted in cells
  void updateCosts(nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j, int max_i, int max_j) override
  {
    resolution_ = grid.getResolution();  // m per cell, for the strip's middle line
    // rule 1, for every person. the [&](...) {...} bit is a tiny function given to paint(): the cost at (x, y)
    for (const Person & p : people_) {
      double r = reach(p);
      paint(grid, min_i, min_j, max_i, max_j, p.x - r, p.y - r, p.x + r, p.y + r,
        [&](double x, double y) {return personCost(p, x, y);});
    }
    // rule 2, for every group of two
    for (const auto & group : groups_) {
      const Person & a = group.first;
      const Person & b = group.second;
      Box between = groupBox(a, b);
      paint(grid, min_i, min_j, max_i, max_j, between.min_x, between.min_y, between.max_x, between.max_y,
        [&](double x, double y) {return groupCost(a, b, x, y);});
    }
    // rule 3, for everyone walking (standing people have an empty box)
    for (const Person & p : people_) {
      Box ahead = predictionBox(p);
      if (!ahead.empty()) {
        paint(grid, min_i, min_j, max_i, max_j, ahead.min_x, ahead.min_y, ahead.max_x, ahead.max_y,
          [&](double x, double y) {return predictionCost(p, x, y);});
      }
    }
  }

  // Nav2 needs these two. we don't keep a grid of our own, so there's nothing to reset or clear
  void reset() override {}
  bool isClearable() override {return false;}

private:
  // Rule 1: the person and their personal space. Lethal inside person_radius, then for someone walking 253 out to
  // walker_core, then fading to 0 at personal_space, which reaches motion_stretch metres further per m/s in the
  // direction someone walks.
  double personCost(const Person & p, double x, double y) const
  {
    double dx = x - p.x, dy = y - p.y;  // from the person to the cell
    double d = std::hypot(dx, dy);  // the distance between them
    if (d <= person_radius_) {
      return nav2_costmap_2d::LETHAL_OBSTACLE;  // inside the person: same as a wall
    }
    double core = coreRadius(p);
    if (d <= core) {
      // close around someone walking: 253, the cost a cell gets when the robot's centre there would touch an obstacle
      // (the cyan in RViz). The planner won't put the robot's centre on it. MPPI doesn't count it as a collision (it
      // checks the whole footprint) but adds its critical_cost (300) for every point of a trajectory in it
      return nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    }
    double space = std::max(personal_space_, core);  // their space can't be smaller than the core
    double speed = std::hypot(p.vx, p.vy);
    if (speed >= min_speed_) {
      // someone walking: their space is stretched out in front of them
      double ahead = (dx * p.vx + dy * p.vy) / (d * speed);  // 1 straight ahead of them, 0 beside, < 0 behind
      space += motion_stretch_ * speed * std::max(0.0, ahead);
    }
    if (d >= space) {
      return 0.0;  // outside their space: free
    }
    // in between: `out` goes from 0 at the person's edge to 1 at the edge of their space. The cost stays high through
    // the middle of their space and only drops near its edge: 1 - out * out is still 3/4 of the cost halfway out and
    // half of it 70% of the way out. It used to be (1 - out) squared, a tenth of the cost 70% of the way out: the wide
    // outer part cost almost nothing, so the path only kept away from the lethal middle, like from a chair (X)
    double out = (d - core) / (space - core);
    return personal_space_cost_ * (1.0 - out * out);
  }

  // How far out from someone the 253 disc reaches before their personal space starts fading. Someone walking can turn
  // or speed up at any moment, so they get walker_core: as big as the cyan disc a 0.6 m lethal walker had (0.6 m plus
  // the robot's inscribed radius, 0.26 m). Lethal is still only the 0.3 m person: the 0.6 m lethal disc
  // (tried first, Z) was too big a "wall" and a walker coming near would leave the robot inside it.
  // Someone standing gets no 253 disc of their own, only the inflation layer's one around their lethal 0.3 m.
  double coreRadius(const Person & p) const
  {
    double speed = std::hypot(p.vx, p.vy);
    if (speed >= min_speed_) {
      return std::max(walker_core_, person_radius_);
    }
    return person_radius_;
  }

  // Rule 2: don't pass between two people who are together. The space they share is the circle with the two of
  // them on its edge (its middle is halfway between them), and all of it costs group_cost.
  // It's the same cost all the way across, not fading, because what the planner weighs is the cost a path picks up
  // crossing it against the extra length of going around. Across ~2 m at 252, that's worth a detour of about 4 m
  // (with the planner's cost_penalty 2.0, Y; at 1.0 it was ~2 m and the robot cut through). The 0.6 m strip at 220 it
  // replaced was only worth ~0.5 m, so once the paths were made straighter the planner cut between the two people.
  // Still not a wall: with no way around (a corridor), the robot goes through.
  double groupCost(const Person & a, const Person & b, double x, double y) const
  {
    double mid_x = (a.x + b.x) / 2.0, mid_y = (a.y + b.y) / 2.0;  // halfway between them
    double radius = std::hypot(b.x - a.x, b.y - a.y) / 2.0;  // half the distance between them
    return std::hypot(x - mid_x, y - mid_y) <= radius ? group_cost_ : 0.0;  // inside: expensive, outside: nothing
  }

  // The box around the space between two people: around the circle with the two of them on its edge.
  Box groupBox(const Person & a, const Person & b) const
  {
    Box box;
    double mid_x = (a.x + b.x) / 2.0, mid_y = (a.y + b.y) / 2.0;
    double radius = std::hypot(b.x - a.x, b.y - a.y) / 2.0;
    box.add(mid_x - radius, mid_y - radius, mid_x + radius, mid_y + radius);
    return box;
  }

  // Rule 3: where a walker is going. The strip of prediction_width along their velocity, as far as they walk in
  // prediction_time, all of it at prediction_cost (253, cyan: the planner treats it as a wall for the robot's centre,
  // MPPI keeps out of it). It used to fade from 200 to 0 and the robot drove on into the walker's way (Z).
  // With prediction_line (the planner's costmap only), a thin lethal line down its middle: Nav2 only plans again when
  // something lethal is under the robot's outline somewhere along the path, and the walker's own lethal middle only
  // gets there once they're nearly on the path. The line makes the whole strip count. prediction_line_width wide,
  // and never under 1.5 cells, so the path check, which traces the outline cell by cell, can't slip through it on a
  // diagonal.
  double predictionCost(const Person & p, double x, double y) const
  {
    double speed = std::hypot(p.vx, p.vy);
    double ahead = ((x - p.x) * p.vx + (y - p.y) * p.vy) / speed;  // metres along their path
    double aside = std::abs((y - p.y) * p.vx - (x - p.x) * p.vy) / speed;  // metres beside it
    double length = speed * prediction_time_;  // how far they walk in prediction_time
    if (ahead < 0.0 || ahead > length || aside > prediction_width_ / 2.0) {
      return 0.0;  // behind them, past where they'll be, or too far to the side
    }
    if (prediction_line_ && aside <= std::max(prediction_line_width_ / 2.0, 0.75 * resolution_)) {
      return nav2_costmap_2d::LETHAL_OBSTACLE;  // the middle line
    }
    return prediction_cost_;  // the same all along, so the far end counts as much as right in front of them
  }

  // The box around a walker's predicted path. Empty for someone standing, or with the prediction switched off.
  Box predictionBox(const Person & p) const
  {
    Box box;
    double speed = std::hypot(p.vx, p.vy);
    if (speed > 0.0 && speed >= min_speed_ && prediction_time_ > 0.0) {
      double w = prediction_width_ / 2.0;
      double end_x = p.x + p.vx * prediction_time_, end_y = p.y + p.vy * prediction_time_;  // where they'll be
      box.add(std::min(p.x, end_x) - w, std::min(p.y, end_y) - w, std::max(p.x, end_x) + w, std::max(p.y, end_y) + w);
    }
    return box;
  }

  // How far from a person their personal space can reach.
  double reach(const Person & p) const
  {
    double speed = std::hypot(p.vx, p.vy);
    return std::max(coreRadius(p), personal_space_ + (speed >= min_speed_ ? motion_stretch_ * speed : 0.0));
  }

  // Write cost(x, y) into each cell of the box [x0, x1] x [y0, y1] that is inside the part of the costmap being
  // updated, keeping whichever cost is higher. An unknown cell takes our cost, so a person standing somewhere not
  // mapped yet still counts. Under the robot itself (within its circumscribed radius) our cost is kept to 252: a
  // walker's cyan strip or disc reaching the robot would otherwise put its centre "in collision", and every replan
  // would fail until they'd gone (the same reason people right next to the robot are left out, ignore_radius).
  void paint(
    nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j, int max_i, int max_j,
    double x0, double y0, double x1, double y1, std::function<double(double, double)> cost) const
  {
    // the circle around the robot's centre that holds its whole footprint
    double robot_radius = layered_costmap_->getCircumscribedRadius();
    // the box's corners, in cells ("EnforceBounds" = cut off at the edges of the costmap)
    int i0, j0, i1, j1;
    grid.worldToMapEnforceBounds(x0, y0, i0, j0);
    grid.worldToMapEnforceBounds(x1, y1, i1, j1);
    // every cell of the box that is also inside the area Nav2 is updating (max_i and max_j themselves are not in it)
    for (int j = std::max(j0, min_j); j <= std::min(j1, max_j - 1); ++j) {
      for (int i = std::max(i0, min_i); i <= std::min(i1, max_i - 1); ++i) {
        double x, y;
        grid.mapToWorld(i, j, x, y);  // the middle of the cell, in metres
        double c = std::min(cost(x, y), 254.0);  // 254 is the highest real cost there is (lethal)
        if (c > 252.0 && std::hypot(x - robot_x_, y - robot_y_) <= robot_radius) {
          c = 252.0;  // under the robot: expensive, never a wall
        }
        unsigned char old = grid.getCost(i, j);  // what the layers before us already put there
        // only write if our cost is higher, so we never erase a wall from the map
        if (c >= 1.0 && (old == nav2_costmap_2d::NO_INFORMATION || old < c)) {
          grid.setCost(i, j, static_cast<unsigned char>(c));
        }
      }
    }
  }

  // The latest people, in the costmap's frame. Nobody if the layer is off or /people stopped coming. People within
  // ignore_radius of the robot are left out: that is the person holding the handle, and a lethal cell on the robot
  // would stop the planner from finding any path.
  std::vector<Person> currentPeople(double robot_x, double robot_y)
  {
    std::vector<Person> people;
    // take the latest message while holding the lock, so the subscription can't swap it at the same moment
    navigoat_msgs::msg::People::ConstSharedPtr msg;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      msg = latest_;
    }
    // layer switched off, no message yet, or the message is too old (people_node stopped): nobody
    if (!enabled_ || !msg || (clock_->now() - rclcpp::Time(msg->header.stamp, RCL_ROS_TIME)).seconds() > people_timeout_) {
      return people;
    }

    // the people are in the map frame, but the local costmap is in odom: ask TF for the transform between the two
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_->lookupTransform(layered_costmap_->getGlobalFrameID(), msg->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: cannot place people: %s", name_.c_str(), e.what());
      return people;
    }
    // on flat ground the transform is just a rotation by yaw, then a shift by the translation
    const auto & q = t.transform.rotation;
    double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    double c = std::cos(yaw), s = std::sin(yaw);
    for (const auto & p : msg->people) {
      // the position gets rotated and shifted, the velocity only rotated (a speed doesn't move with the frame)
      Person out{
        c * p.position.x - s * p.position.y + t.transform.translation.x,
        s * p.position.x + c * p.position.y + t.transform.translation.y,
        c * p.velocity.x - s * p.velocity.y,
        s * p.velocity.x + c * p.velocity.y};
      if (std::hypot(out.x - robot_x, out.y - robot_y) > ignore_radius_) {
        people.push_back(out);
      }
    }
    return people;
  }

  // Read the parameters again, so a change made while running is used from the next update.
  void readParameters()
  {
    auto node = node_.lock();
    // a small helper, so we don't have to write node->get_parameter(name_ + "." + ...) every single time
    auto get = [&](const std::string & name) {return node->get_parameter(name_ + "." + name);};
    enabled_ = get("enabled").as_bool();
    people_timeout_ = get("people_timeout").as_double();
    ignore_radius_ = get("ignore_radius").as_double();
    person_radius_ = get("person_radius").as_double();
    walker_core_ = get("walker_core").as_double();
    personal_space_ = get("personal_space").as_double();
    // the costs are kept between 0 and 252 (clamp), so a typo can never turn them into walls
    personal_space_cost_ = std::clamp<int64_t>(get("personal_space_cost").as_int(), 0, 252);
    motion_stretch_ = get("motion_stretch").as_double();
    min_speed_ = get("min_speed").as_double();
    group_distance_ = get("group_distance").as_double();
    group_cost_ = std::clamp<int64_t>(get("group_cost").as_int(), 0, 252);
    prediction_time_ = get("prediction_time").as_double();
    prediction_width_ = get("prediction_width").as_double();
    // up to 253 here: the strip may be cyan (never lethal, a walker's path isn't a wall)
    prediction_cost_ = std::clamp<int64_t>(get("prediction_cost").as_int(), 0, 253);
    prediction_line_ = get("prediction_line").as_bool();
    prediction_line_width_ = get("prediction_line_width").as_double();
  }

  // the parameters, filled in by readParameters() (the _ at the end is how we name the class's own variables)
  double people_timeout_, ignore_radius_, person_radius_, walker_core_, personal_space_, personal_space_cost_;
  double motion_stretch_;
  double min_speed_, group_distance_, group_cost_, prediction_time_, prediction_width_, prediction_cost_;
  bool prediction_line_ = false;
  double prediction_line_width_ = 0.15;
  double robot_x_ = 0.0, robot_y_ = 0.0;  // where the robot was at the last update
  double resolution_ = 0.05;  // m per cell, from the costmap at the last update

  rclcpp::Subscription<navigoat_msgs::msg::People>::SharedPtr sub_;  // the /people subscription
  std::mutex mutex_;  // latest_ is written by the subscription and read by the costmap updates
  navigoat_msgs::msg::People::ConstSharedPtr latest_;
  std::vector<Person> people_;  // found in updateBounds, drawn in updateCosts
  std::vector<std::pair<Person, Person>> groups_;
  Box last_;  // where the people were drawn last time
};

}  // namespace social_layer

// this line is what lets Nav2 load our class as a plugin
PLUGINLIB_EXPORT_CLASS(social_layer::SocialLayer, nav2_costmap_2d::Layer)
