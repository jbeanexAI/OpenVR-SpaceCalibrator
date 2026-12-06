#pragma once

#include "../TrackerLead.h"

#include <string>
#include <vector>

struct LeadTracker
{
	std::string serial, role;
	lead::Group group = lead::Group::None;
	double leadMs = 0;
};

struct LeadStatus
{
	lead::Leads leads;
	std::vector<LeadTracker> trackers;
	std::string driver;
	bool driverActive = false;
};

// Re-reads the lead settings, the Lighthouse trackers' roles and the driver's status at most once a second.
const LeadStatus &LeadRefresh(double time);
void LeadSet(lead::Group group, double ms);
