#pragma once

#include "multi_session_factor_graph.h"
#include "session_store.h"

#include <string>
#include <vector>

//! Reads a step 3 project (.mjp) into `sessions` (unloaded, in file order) and `edges`. A file without session IDs
//! (written before they were added) gets ID = position in the file. An edge to a session the file does not list is
//! marked invalid. On failure (unreadable file, duplicate session ID) the outputs are left unchanged.
bool loadProjectFile(const std::string& file_name, SessionStore& sessions, std::vector<Edge>& edges);

//! Writes all sessions in project order and the valid edges. Edges keep the session positions next to the IDs, so
//! releases that predate session IDs still read the file.
bool saveProjectFile(const std::string& file_name, const SessionStore& sessions, const std::vector<Edge>& edges);
