/* The debris fragments, stepped in a worker of their own beside the simulation (see remote/serve in debris.js). */
importScripts(...['structures.js', 'physics.js', 'debris.js'].map(f => f + self.location.search));
DEBRIS.serve();
