//
// pedsim - A microscopic pedestrian simulation system.
// Copyright (c) 2003 - 2012 by Christian Gloor
// Modified by Ronja Gueldenring
//

#ifndef _ped_agent_h_
#define _ped_agent_h_ 1

#ifdef WIN32
#define LIBEXPORT __declspec(dllexport)
#else
#define LIBEXPORT
#endif

#include "ped_vector.h"
#include <iostream>
#include <vector>
#include <nav_msgs/OccupancyGrid.h>
#include <deque>
#include <set>

using namespace std;

namespace Ped {
class Tscene;
class Twaypoint;

/// \example example.cpp

/// This is the main class of the library. It contains the Tagent, which
/// eventually will move through the
/// Tscene and interact with Tobstacle and other Tagent. You can use it as it
/// is, and access the agent's
/// coordinates using the getx() etc methods. Or, if you want to change the way
/// the agent behaves, you can
/// derive a new class from it, and overwrite the methods you want to change.
/// This is also a convenient way
/// to get access to internal variables not available though public methods,
/// like the individual forces that
/// affect the agent.
/// \author  chgloor
/// \date    2003-12-26
class LIBEXPORT Tagent {
 public:
  enum AgentType {
    ADULT,
    CHILD,
    ELDER,
    VEHICLE,
    SERVICEROBOT,
    ROBOT,
  };

  Tagent();
  virtual ~Tagent();

  virtual void updateState(){};
  virtual void computeForces();
  virtual void move(double stepSizeIn);
  virtual double keepDistanceForceFunction(double distance);
  virtual Tvector keepDistanceForce();
  virtual Tvector desiredForce();
  virtual Tvector robotForce();
  virtual Tvector socialForce() const;
  virtual Tvector obstacleForce();
  virtual Tvector myForce(Tvector desired);
  virtual Twaypoint* getCurrentWaypoint() const = 0;
  virtual Tvector getFreshForce();

  // Applies a committed-side robot bypass using a robot position supplied by
  // the simulator layer. Returns true when this method handled movement for
  // the current tick. The implementation lives in ped_agent.cpp.
  bool applyExternalRobotAvoidance(const Tvector& robotPosition,
                                   double stepSizeIn);

  virtual void setPosition(double px, double py, double pz = 0);
  virtual void setType(AgentType typeIn) { type = typeIn; };
  virtual void setVmax(double vmax);
  virtual void SetRadius(double radius) { agentRadius = radius; }

  void setTeleop(bool opstatus) { teleop = opstatus; }
  void setRobotPosDiffScalingFactor(double scalingFactor);

  pedsim::id getId() const { return id; };
  AgentType getType() const { return type; };
  double getVmax() const { return vmax * factorVmax; };
  double getRelaxationTime() const { return relaxationTime; };
  bool getTeleop() { return teleop; }
  double getRobotPosDiffScalingFactor() const { return robotPosDiffScalingFactor; };

  // these getter should replace the ones later (returning the individual vector
  // values)
  const Tvector& getPosition() const { return p; }
  const Tvector getForce() const;
  const Tvector& getVelocity() const { return v; }
  const Tvector& getAcceleration() const { return a; }

  double getx() const { return p.x; };
  double gety() const { return p.y; };
  double getz() const { return p.z; };
  double getvx() const { return v.x; };
  double getvy() const { return v.y; };
  double getvz() const { return v.z; };
  double getax() const { return a.x; };
  double getay() const { return a.y; };
  double getaz() const { return a.z; };

  void setvx(double vv) { v.x = vv; }
  void setvy(double vv) { v.y = vv; }

  void setv(Tvector vIn) { v = vIn; }
  void seta(Tvector aIn) { a = aIn; }

  virtual void setForceFactorDesired(double f);
  virtual void setForceFactorSocial(double f);
  virtual void setForceFactorObstacle(double f);

  void assignScene(Tscene* sceneIn);
  void removeAgentFromNeighbors(const Tagent* agentIn);

  std::vector<double> LinearSpacedArray(double a, double b, std::size_t N);
  std::vector<int> odomPosToMapIndex(Ped::Tvector pos);
  bool isOccupied(Ped::Tvector pos);
  Ped::Tvector* getClosestObstaclePos(std::vector<Ped::Tvector > considered_positions, Ped::Tvector pos);
  std::vector<Ped::Tvector > getSurroundingPositions(Ped::Tvector pos);
  double obstacleForceFunction(double distance);

  static int staticid;
  pedsim::id id;
  int obstacleForceRange;
  double keepDistanceForceDistance;
  double keepDistanceForceDistanceDefault;
  Tvector keepDistanceTo;
  double vmaxDefault;
  double forceFactorDesired;
  double forceFactorSocial;
  double forceFactorObstacle;
  double forceFactorRobot;
  std::string configuration;

  void overrideForce();
  void overrideForce(Ped::Tvector pose);

  void overrideVmax(double factor_);

 protected:
  Tvector p;  ///< current position of the agent
  Tvector v;  ///< current velocity of the agent
  Tvector a;  ///< current acceleration of the agent
  AgentType type;
  double vmax;
  double agentRadius;
  double angleToRobot;
  double relaxationTime;
  bool teleop;
  double robotPosDiffScalingFactor;

  double forceSigmaObstacle;
  double forceSigmaRobot;
  double still_time;

  Ped::Tscene* scene;

  // Subclasses can call this after directly modifying p to keep the spatial
  // hash consistent. Defined in ped_agent.cpp where Tscene is complete.
  void syncScenePosition();

  Ped::Tvector desiredDirection;
  set<const Ped::Tagent*> neighbors;

  Ped::Tvector desiredforce;
  Ped::Tvector socialforce;
  Ped::Tvector obstacleforce;
  Ped::Tvector robotforce;
  Ped::Tvector myforce;
  Ped::Tvector keepdistanceforce;

  Ped::Tvector forceOverride;
  bool isForceOverridden = false;

  double factorVmax = 1.f;

  // Set by the Agent layer when a global path sub-goal is active.
  // move() and applyExternalRobotAvoidance() use this to override the
  // waypoint direction produced by desiredForce().
  Ped::Tvector pathSubGoal;
  bool         hasPathSubGoal = false;

 public:
  // Walking-group membership (-1 = not in a group). Set by the simulator layer.
  // Members of the same group skip the social force and the proximity
  // slowdown triggers between each other; group cohesion is handled by the
  // group forces and by groupSpeedFactor.
  int    groupId = -1;
  // Multiplies the cruise speed in move(); set every tick by the group logic
  // (<1 when ahead of the formation slot, >1 when lagging behind).
  double groupSpeedFactor = 1.0;
};
}
#endif
