#pragma once
#include "avatelier/body/geometry.hpp"

namespace avatelier::detail
{
struct HumeralAttachments
{
    PointMm tuberosity, lateralTriceps;
};
HumeralAttachments humeral_attachments(const AnatomyPart &humerus, double sign, double scale);
}
