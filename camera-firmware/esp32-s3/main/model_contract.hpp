#pragma once
#include <cstdint>
#include <cstddef>
struct OutputSpec { const char* name; int height,width,channels,exponent,offset,bytes; };
struct FrameInfo { int width,height; };
static const OutputSpec kOutputs[] = {
  {"box0",40,40,4,-4,0,6400},
  {"score0",40,40,5,-3,6400,8000},
  {"box1",20,20,4,-4,14400,1600},
  {"score1",20,20,5,-2,16000,2000},
  {"box2",10,10,4,-4,18000,400},
  {"score2",10,10,5,-3,18400,500},
};

static constexpr int kInputBytes=307200;
static constexpr int kOutputBytes=18900;
static constexpr const char* kModelSha="87d0260d141131289e39971538341cf2e5b9a6139528c2a11b33bdbda734a0ea";
