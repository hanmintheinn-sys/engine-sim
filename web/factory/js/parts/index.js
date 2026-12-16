import { registry } from '../part_registry.js';
import { registerStarterParts } from './starter_parts.js';

// To add new part packs later: import and call registerXxxParts(registry) below.
registerStarterParts(registry);

export { registry };
