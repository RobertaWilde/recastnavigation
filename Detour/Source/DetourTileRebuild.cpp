#include <string.h>
#include <new>

#include "DetourTileRebuild.h"
#include "DetourAlloc.h"

static const int DT_TILE_REBUILD_SIDE_LAYER = 8;

static int dtTileRebuildSideDx(const int side)
{
	static const int dx[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
	return (side >= 0 && side < 8) ? dx[side] : 0;
}

static int dtTileRebuildSideDy(const int side)
{
	static const int dy[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
	return (side >= 0 && side < 8) ? dy[side] : 0;
}

static int dtTileRebuildCountLinksToSlot(const dtNavMesh* nav,
										const dtMeshTile* source,
										const unsigned int targetSlot)
{
	if (!nav || !source || !source->header || !source->polys || !source->links)
		return 0;

	int count = 0;
	for (int polyIndex = 0; polyIndex < source->header->polyCount; ++polyIndex)
	{
		const dtPoly* poly = &source->polys[polyIndex];
		for (unsigned int linkIndex = poly->firstLink;
			 linkIndex != DT_NULL_LINK;
			 linkIndex = source->links[linkIndex].next)
		{
			unsigned int salt = 0;
			unsigned int tileSlot = 0;
			unsigned int polyIndexInTile = 0;
			nav->decodePolyId(source->links[linkIndex].ref, salt, tileSlot, polyIndexInTile);
			if (tileSlot == targetSlot)
				++count;
		}
	}
	return count;
}

static bool dtTileRebuildHasPortalEdge(const dtMeshTile* tile, const int side)
{
	if (!tile || !tile->header || !tile->polys)
		return false;

	for (int polyIndex = 0; polyIndex < tile->header->polyCount; ++polyIndex)
	{
		const dtPoly* poly = &tile->polys[polyIndex];
		for (int edgeIndex = 0; edgeIndex < poly->vertCount; ++edgeIndex)
		{
			const unsigned short neighborData = poly->neis[edgeIndex];
			if ((neighborData & DT_EXT_LINK) && (neighborData & 0xff) == side)
				return true;
		}
	}
	return false;
}

static void dtTileRebuildFillNeighbor(dtTileRebuildCoordinator* coordinator,
									 dtTileRebuildNeighbor* neighbor,
									 const int sourceX, const int sourceY, const int sourceLayer,
									 const int x, const int y, const int layer, const int side)
{
	const dtNavMesh* nav = coordinator->getNavMesh();

	memset(neighbor, 0, sizeof(*neighbor));
	neighbor->x = x;
	neighbor->y = y;
	neighbor->layer = layer;
	neighbor->side = side;
	neighbor->recordIndex = coordinator->findRecordIndex(x, y, layer);

	const dtMeshTile* source = nav->getTileAt(sourceX, sourceY, sourceLayer);
	const dtMeshTile* target = nav->getTileAt(x, y, layer);
	if (!target || !target->header)
		return;

	neighbor->tileRef = nav->getTileRef(target);
	neighbor->flags |= DT_TILE_REBUILD_NEIGHBOR_GRID;

	const dtTileRebuildRecord* neighborRecord = coordinator->getRecord(neighbor->recordIndex);
	if (neighborRecord)
		neighbor->generation = neighborRecord->rebuildGeneration;

	const unsigned int targetSlot = nav->decodePolyIdTile(neighbor->tileRef);
	if (source && source->header)
	{
		const unsigned int sourceSlot = nav->decodePolyIdTile(nav->getTileRef(source));
		neighbor->outgoingLinkCount =
			dtTileRebuildCountLinksToSlot(nav, source, targetSlot);
		neighbor->incomingLinkCount =
			dtTileRebuildCountLinksToSlot(nav, target, sourceSlot);
		if (neighbor->outgoingLinkCount > 0)
			neighbor->flags |= DT_TILE_REBUILD_NEIGHBOR_OUT_LINK;
		if (neighbor->incomingLinkCount > 0)
			neighbor->flags |= DT_TILE_REBUILD_NEIGHBOR_IN_LINK;
		if (neighbor->outgoingLinkCount > 0 && neighbor->incomingLinkCount > 0)
			neighbor->flags |= DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL;
		if (side >= 0 && side <= 6 && (side & 1) == 0 &&
			dtTileRebuildHasPortalEdge(source, side))
		{
			neighbor->flags |= DT_TILE_REBUILD_NEIGHBOR_PORTAL;
		}
	}
}

dtTileRebuildCoordinator::dtTileRebuildCoordinator()
	: m_nav(0)
	, m_records(0)
	, m_recordCount(0)
	, m_recordCapacity(0)
	, m_generation(0)
	, m_dirtySequence(0)
{
	memset(&m_locks, 0, sizeof(m_locks));
}

dtTileRebuildCoordinator::~dtTileRebuildCoordinator()
{
	dtFree(m_records);
	m_records = 0;
	m_recordCount = 0;
	m_recordCapacity = 0;
}

dtStatus dtTileRebuildCoordinator::init(dtNavMesh* nav)
{
	if (!nav)
		return DT_FAILURE | DT_INVALID_PARAM;

	if (m_records)
	{
		dtFree(m_records);
		m_records = 0;
		m_recordCount = 0;
		m_recordCapacity = 0;
	}

	m_nav = nav;
	m_generation = 0;
	m_dirtySequence = 0;
	return syncTable();
}

dtNavMesh* dtTileRebuildCoordinator::getNavMesh() const
{
	return m_nav;
}

dtStatus dtTileRebuildCoordinator::ensureRecordCapacity(const int required)
{
	if (required <= m_recordCapacity)
		return DT_SUCCESS;

	int capacity = m_recordCapacity > 0 ? m_recordCapacity * 2 : 16;
	if (capacity < required)
		capacity = required;

	dtTileRebuildRecord* records =
		(dtTileRebuildRecord*)dtAlloc(sizeof(dtTileRebuildRecord) * capacity, DT_ALLOC_PERM);
	if (!records)
		return DT_FAILURE | DT_OUT_OF_MEMORY;

	if (m_records && m_recordCount > 0)
		memcpy(records, m_records, sizeof(dtTileRebuildRecord) * m_recordCount);

	dtFree(m_records);
	m_records = records;
	m_recordCapacity = capacity;
	return DT_SUCCESS;
}

int dtTileRebuildCoordinator::addRecord(const int x, const int y, const int layer)
{
	if (dtStatusFailed(ensureRecordCapacity(m_recordCount + 1)))
		return -1;

	const int index = m_recordCount++;
	dtTileRebuildRecord* record = &m_records[index];
	memset(record, 0, sizeof(*record));
	record->x = x;
	record->y = y;
	record->layer = layer;
	return index;
}

int dtTileRebuildCoordinator::findRecordIndex(const int x, const int y, const int layer) const
{
	for (int index = 0; index < m_recordCount; ++index)
	{
		const dtTileRebuildRecord* record = &m_records[index];
		if (record->x == x && record->y == y && record->layer == layer)
			return index;
	}
	return -1;
}

const dtTileRebuildRecord* dtTileRebuildCoordinator::findRecord(const int x, const int y, const int layer) const
{
	const int index = findRecordIndex(x, y, layer);
	return index >= 0 ? &m_records[index] : 0;
}

dtTileRebuildRecord* dtTileRebuildCoordinator::findRecordMutable(const int x, const int y, const int layer)
{
	const int index = findRecordIndex(x, y, layer);
	return index >= 0 ? &m_records[index] : 0;
}

int dtTileRebuildCoordinator::getRecordCount() const
{
	return m_recordCount;
}

const dtTileRebuildRecord* dtTileRebuildCoordinator::getRecord(const int index) const
{
	if (index < 0 || index >= m_recordCount)
		return 0;
	return &m_records[index];
}

dtStatus dtTileRebuildCoordinator::syncTable()
{
	if (!m_nav)
		return DT_FAILURE | DT_INVALID_PARAM;

	const dtNavMesh* nav = m_nav;
	const int maxTiles = nav->getMaxTiles();

	for (int slot = 0; slot < maxTiles; ++slot)
	{
		const dtMeshTile* tile = nav->getTile(slot);
		if (!tile || !tile->header)
			continue;

		const int x = tile->header->x;
		const int y = tile->header->y;
		const int layer = tile->header->layer;
		int index = findRecordIndex(x, y, layer);
		if (index < 0)
		{
			index = addRecord(x, y, layer);
			if (index < 0)
				return DT_FAILURE | DT_OUT_OF_MEMORY;
		}

		dtTileRebuildRecord* record = &m_records[index];
		record->x = x;
		record->y = y;
		record->layer = layer;
		record->slot = slot;
		record->tileRef = nav->getTileRef(tile);
		record->salt = nav->decodePolyIdSalt(record->tileRef);
		record->flags |= DT_TILE_REBUILD_RECORD_PRESENT;
		record->flags &= (unsigned int)~DT_TILE_REBUILD_RECORD_DELETED;
	}

	for (int index = 0; index < m_recordCount; ++index)
	{
		dtTileRebuildRecord* record = &m_records[index];
		if ((record->flags & DT_TILE_REBUILD_RECORD_PRESENT) == 0)
			continue;

		const dtMeshTile* current = m_nav->getTileAt(record->x, record->y, record->layer);
		if (!current || !current->header)
		{
			record->flags &= (unsigned int)~DT_TILE_REBUILD_RECORD_PRESENT;
			record->flags |= DT_TILE_REBUILD_RECORD_DELETED;
			continue;
		}

		record->tileRef = m_nav->getTileRef(current);
		record->salt = m_nav->decodePolyIdSalt(record->tileRef);
		record->slot = (int)m_nav->decodePolyIdTile(record->tileRef);
	}

	refreshAllNeighbors();
	return DT_SUCCESS;
}

dtStatus dtTileRebuildCoordinator::markDirty(const int x, const int y, const int layer)
{
	if (!m_nav)
		return DT_FAILURE | DT_INVALID_PARAM;

	int index = findRecordIndex(x, y, layer);
	if (index < 0)
	{
		index = addRecord(x, y, layer);
		if (index < 0)
			return DT_FAILURE | DT_OUT_OF_MEMORY;
	}

	dtTileRebuildRecord* record = &m_records[index];
	record->flags |= DT_TILE_REBUILD_RECORD_DIRTY;
	record->dirtyGeneration = ++m_dirtySequence;
	return DT_SUCCESS;
}

dtStatus dtTileRebuildCoordinator::markDirtyTile(const dtTileRef ref)
{
	if (!m_nav || !ref)
		return DT_FAILURE | DT_INVALID_PARAM;

	const dtMeshTile* tile = m_nav->getTileByRef(ref);
	if (!tile || !tile->header)
		return DT_FAILURE | DT_INVALID_PARAM;

	return markDirty(tile->header->x, tile->header->y, tile->header->layer);
}

dtStatus dtTileRebuildCoordinator::clearDirty(const int x, const int y, const int layer)
{
	dtTileRebuildRecord* record = findRecordMutable(x, y, layer);
	if (!record)
		return DT_FAILURE | DT_INVALID_PARAM;
	record->flags &= (unsigned int)~DT_TILE_REBUILD_RECORD_DIRTY;
	return DT_SUCCESS;
}

int dtTileRebuildCoordinator::getDirtyCount() const
{
	int count = 0;
	for (int index = 0; index < m_recordCount; ++index)
	{
		if (m_records[index].flags & DT_TILE_REBUILD_RECORD_DIRTY)
			++count;
	}
	return count;
}

bool dtTileRebuildCoordinator::isDirty(const int x, const int y, const int layer) const
{
	const dtTileRebuildRecord* record = findRecord(x, y, layer);
	return record != 0 && (record->flags & DT_TILE_REBUILD_RECORD_DIRTY) != 0;
}

dtStatus dtTileRebuildCoordinator::removeTileAt(const int x, const int y, const int layer,
												unsigned char** data, int* dataSize)
{
	if (!m_nav)
		return DT_FAILURE | DT_INVALID_PARAM;

	const dtMeshTile* tile = m_nav->getTileAt(x, y, layer);
	if (!tile || !tile->header)
		return DT_FAILURE | DT_INVALID_PARAM;

	const dtTileRef ref = m_nav->getTileRef(tile);
	lockExclusive();
	dtStatus status = m_nav->removeTile(ref, data, dataSize);
	if (dtStatusSucceed(status))
		status = syncTable();
	unlockExclusive();
	return status;
}

dtStatus dtTileRebuildCoordinator::removeTileRef(const dtTileRef ref,
												  unsigned char** data, int* dataSize)
{
	if (!m_nav || !ref)
		return DT_FAILURE | DT_INVALID_PARAM;

	lockExclusive();
	dtStatus status = m_nav->removeTile(ref, data, dataSize);
	if (dtStatusSucceed(status))
		status = syncTable();
	unlockExclusive();
	return status;
}

void dtTileRebuildCoordinator::setLockCallbacks(const dtTileRebuildLockCallbacks* callbacks)
{
	if (callbacks)
		memcpy(&m_locks, callbacks, sizeof(m_locks));
	else
		memset(&m_locks, 0, sizeof(m_locks));
}

void dtTileRebuildCoordinator::lockShared() const
{
	if (m_locks.lockShared)
		m_locks.lockShared(m_locks.userData);
}

void dtTileRebuildCoordinator::unlockShared() const
{
	if (m_locks.unlockShared)
		m_locks.unlockShared(m_locks.userData);
}

void dtTileRebuildCoordinator::lockExclusive()
{
	if (m_locks.lockExclusive)
		m_locks.lockExclusive(m_locks.userData);
}

void dtTileRebuildCoordinator::unlockExclusive()
{
	if (m_locks.unlockExclusive)
		m_locks.unlockExclusive(m_locks.userData);
}

unsigned int dtTileRebuildCoordinator::getGeneration() const
{
	return m_generation;
}

void dtTileRebuildCoordinator::refreshNeighbors(dtTileRebuildRecord* record)
{
	if (!record || !m_nav)
		return;

	record->neighborCount = 0;

	for (int side = 0; side < 8 && record->neighborCount < DT_TILE_REBUILD_MAX_NEIGHBORS; ++side)
	{
		const int x = record->x + dtTileRebuildSideDx(side);
		const int y = record->y + dtTileRebuildSideDy(side);
		dtTileRebuildNeighbor* neighbor = &record->neighbors[record->neighborCount++];
		dtTileRebuildFillNeighbor(this, neighbor,
								  record->x, record->y, record->layer,
								  x, y, record->layer, side);
	}

	const dtMeshTile* layerTiles[32];
	const int layerTileCount = m_nav->getTilesAt(record->x, record->y, layerTiles, 32);
	for (int index = 0; index < layerTileCount; ++index)
	{
		const dtMeshTile* layerTile = layerTiles[index];
		if (!layerTile || !layerTile->header || layerTile->header->layer == record->layer)
			continue;
		if (record->neighborCount >= DT_TILE_REBUILD_MAX_NEIGHBORS)
			break;

		dtTileRebuildNeighbor* neighbor = &record->neighbors[record->neighborCount++];
		dtTileRebuildFillNeighbor(this, neighbor,
								  record->x, record->y, record->layer,
								  record->x, record->y, layerTile->header->layer,
								  DT_TILE_REBUILD_SIDE_LAYER);
	}
}

void dtTileRebuildCoordinator::refreshAllNeighbors()
{
	for (int index = 0; index < m_recordCount; ++index)
		refreshNeighbors(&m_records[index]);
}

dtStatus dtTileRebuildCoordinator::commitRecordLocked(const int recordIndex,
													  const dtTileRebuildBuildResult* result)
{
	if (!m_nav || !result || !result->data || result->dataSize <= 0 ||
		recordIndex < 0 || recordIndex >= m_recordCount)
	{
		return DT_FAILURE | DT_INVALID_PARAM;
	}
	if (result->dataSize < (int)sizeof(dtMeshHeader))
		return DT_FAILURE | DT_INVALID_PARAM;

	dtTileRebuildRecord* record = &m_records[recordIndex];
	const dtMeshHeader* incomingHeader = (const dtMeshHeader*)result->data;
	if (incomingHeader->magic != DT_NAVMESH_MAGIC ||
		incomingHeader->version != DT_NAVMESH_VERSION ||
		incomingHeader->x != record->x || incomingHeader->y != record->y ||
		incomingHeader->layer != record->layer)
	{
		return DT_FAILURE | DT_INVALID_PARAM;
	}

	record->flags |= DT_TILE_REBUILD_RECORD_REBUILDING;

	const dtMeshTile* existing = m_nav->getTileAt(record->x, record->y, record->layer);
	dtTileRef preserveRef = 0;
	if (existing && existing->header)
	{
		preserveRef = m_nav->getTileRef(existing);
		unsigned char* oldData = 0;
		int oldDataSize = 0;
		const dtStatus removed = m_nav->removeTile(preserveRef, &oldData, &oldDataSize);
		if (dtStatusFailed(removed))
		{
			record->flags &= (unsigned int)~DT_TILE_REBUILD_RECORD_REBUILDING;
			return removed;
		}
	}
	else if ((record->flags & DT_TILE_REBUILD_RECORD_PRESENT) != 0 && record->tileRef != 0)
	{
		const dtMeshTile* stale = m_nav->getTileByRef(record->tileRef);
		if (stale && stale->header &&
			stale->header->x == record->x && stale->header->y == record->y &&
			stale->header->layer == record->layer)
		{
			const dtStatus removed = m_nav->removeTile(record->tileRef, 0, 0);
			if (dtStatusFailed(removed))
			{
				record->flags &= (unsigned int)~DT_TILE_REBUILD_RECORD_REBUILDING;
				return removed;
			}
		}
	}

	dtTileRef newRef = 0;
	const dtStatus added = m_nav->addTile(result->data, result->dataSize, result->flags,
										  preserveRef, &newRef);
	if (dtStatusFailed(added))
	{
		record->flags &= (unsigned int)~(DT_TILE_REBUILD_RECORD_REBUILDING |
										 DT_TILE_REBUILD_RECORD_PRESENT);
		record->flags |= DT_TILE_REBUILD_RECORD_DELETED;
		return added;
	}

	const dtMeshTile* tile = m_nav->getTileAt(record->x, record->y, record->layer);
	if (!tile || !tile->header || newRef == 0)
	{
		record->flags &= (unsigned int)~DT_TILE_REBUILD_RECORD_REBUILDING;
		record->flags |= DT_TILE_REBUILD_RECORD_DELETED;
		return DT_FAILURE | DT_INVALID_PARAM;
	}

	++m_generation;
	if (m_generation == 0)
		++m_generation;

	record->slot = (int)m_nav->decodePolyIdTile(newRef);
	record->tileRef = newRef;
	record->salt = m_nav->decodePolyIdSalt(newRef);
	record->flags |= DT_TILE_REBUILD_RECORD_PRESENT;
	record->flags &= (unsigned int)~(DT_TILE_REBUILD_RECORD_DELETED |
									 DT_TILE_REBUILD_RECORD_REBUILDING);
	record->attemptCount++;
	record->rebuildGeneration = m_generation;

	refreshNeighbors(record);
	for (int neighborIndexOffset = 0; neighborIndexOffset < record->neighborCount; ++neighborIndexOffset)
	{
		const int neighborIndex = record->neighbors[neighborIndexOffset].recordIndex;
		if (neighborIndex >= 0 && neighborIndex < m_recordCount && neighborIndex != recordIndex)
			refreshNeighbors(&m_records[neighborIndex]);
	}

	return DT_SUCCESS;
}

void dtTileRebuildCoordinator::validateRecordLocked(const int recordIndex,
												  dtTileRebuildValidationReport* report) const
{
	if (!report)
		return;

	memset(report, 0, sizeof(*report));
	report->generation = m_generation;
	report->rebuiltTileCount = 1;
	report->status = DT_SUCCESS;

	const dtTileRebuildRecord* record = getRecord(recordIndex);
	if (!record || !m_nav)
	{
		report->seamErrorCount = 1;
		report->status = DT_FAILURE | DT_TILE_REBUILD_VALIDATION_FAILED;
		return;
	}

	const dtMeshTile* tile = m_nav->getTileAt(record->x, record->y, record->layer);
	if (!tile || !tile->header)
	{
		report->seamErrorCount = 1;
		report->status = DT_FAILURE | DT_TILE_REBUILD_VALIDATION_FAILED;
		return;
	}

	for (int polyIndex = 0; polyIndex < tile->header->polyCount; ++polyIndex)
	{
		const dtPoly* poly = &tile->polys[polyIndex];
		for (unsigned int linkIndex = poly->firstLink;
			 linkIndex != DT_NULL_LINK;
			 linkIndex = tile->links[linkIndex].next)
		{
			if (!m_nav->getTileByRef(tile->links[linkIndex].ref))
				++report->brokenLinkCount;
		}
	}

	for (int neighborIndex = 0; neighborIndex < record->neighborCount; ++neighborIndex)
	{
		const dtTileRebuildNeighbor* neighbor = &record->neighbors[neighborIndex];
		if ((neighbor->flags & DT_TILE_REBUILD_NEIGHBOR_PORTAL) == 0)
			continue;
		if (neighbor->outgoingLinkCount == 0 || neighbor->incomingLinkCount == 0)
			++report->seamErrorCount;
	}

	if (report->brokenLinkCount > 0 || report->seamErrorCount > 0)
		report->status = DT_FAILURE | DT_TILE_REBUILD_VALIDATION_FAILED;
}

dtStatus dtTileRebuildCoordinator::rebuildRecord(const int recordIndex,
												 const dtTileRebuildBuildResult* result,
												 dtTileRebuildValidationReport* report)
{
	if (report)
		memset(report, 0, sizeof(*report));
	if (!m_nav || !result || recordIndex < 0 || recordIndex >= m_recordCount)
		return DT_FAILURE | DT_INVALID_PARAM;

	lockExclusive();
	const dtStatus status = commitRecordLocked(recordIndex, result);
	if (dtStatusSucceed(status))
	{
		m_records[recordIndex].flags &= (unsigned int)~DT_TILE_REBUILD_RECORD_DIRTY;
		m_records[recordIndex].flags |= DT_TILE_REBUILD_RECORD_VALIDATED;
		if (report)
			validateRecordLocked(recordIndex, report);
	}
	else if (result->data && (result->flags & DT_TILE_FREE_DATA) != 0)
	{
		dtFree(result->data);
	}
	unlockExclusive();

	return status;
}

dtStatus dtTileRebuildCoordinator::rebuildTileData(const int x, const int y, const int layer,
													unsigned char* data, const int dataSize,
													const int flags,
													dtTileRebuildValidationReport* report)
{
	if (!m_nav || !data || dataSize <= 0)
		return DT_FAILURE | DT_INVALID_PARAM;

	int recordIndex = findRecordIndex(x, y, layer);
	if (recordIndex < 0)
	{
		recordIndex = addRecord(x, y, layer);
		if (recordIndex < 0)
			return DT_FAILURE | DT_OUT_OF_MEMORY;
	}

	dtTileRebuildBuildResult result;
	memset(&result, 0, sizeof(result));
	result.data = data;
	result.dataSize = dataSize;
	result.flags = flags;
	return rebuildRecord(recordIndex, &result, report);
}

dtStatus dtTileRebuildCoordinator::rebuildDirtyTiles(const dtTileRebuildBuilderFn builder,
													void* userData,
													dtTileRebuildValidationReport* report)
{
	if (!m_nav || !builder)
		return DT_FAILURE | DT_INVALID_PARAM;

	if (report)
		memset(report, 0, sizeof(*report));

	dtStatus status = syncTable();
	if (dtStatusFailed(status))
		return status;

	const int recordCount = m_recordCount;
	int* dirtyIndices = (int*)dtAlloc(sizeof(int) * (recordCount > 0 ? recordCount : 1),
									  DT_ALLOC_TEMP);
	if (!dirtyIndices)
		return DT_FAILURE | DT_OUT_OF_MEMORY;

	int dirtyCount = 0;
	for (int index = 0; index < recordCount; ++index)
	{
		if (m_records[index].flags & DT_TILE_REBUILD_RECORD_DIRTY)
			dirtyIndices[dirtyCount++] = index;
	}

	int rebuiltCount = 0;
	for (int dirtyIndex = 0; dirtyIndex < dirtyCount; ++dirtyIndex)
	{
		const int recordIndex = dirtyIndices[dirtyIndex];
		dtTileRebuildRecord recordSnapshot = m_records[recordIndex];

		dtTileRebuildBuildRequest request;
		memset(&request, 0, sizeof(request));
		request.x = recordSnapshot.x;
		request.y = recordSnapshot.y;
		request.layer = recordSnapshot.layer;
		request.generation = m_generation + 1;
		request.attempt = recordSnapshot.attemptCount + 1;
		request.record = &recordSnapshot;

		dtTileRebuildBuildResult result;
		memset(&result, 0, sizeof(result));
		status = builder(userData, &request, &result);
		if (dtStatusFailed(status))
			break;
		if (!result.data || result.dataSize <= 0)
		{
			status = DT_FAILURE | DT_INVALID_PARAM;
			break;
		}

		status = rebuildRecord(recordIndex, &result, 0);
		if (dtStatusFailed(status))
			break;
		++rebuiltCount;
	}

	dtFree(dirtyIndices);
	if (dtStatusFailed(status))
		return status;

	dtTileRebuildValidationReport temporaryReport;
	dtTileRebuildValidationReport* validationReport = report ? report : &temporaryReport;
	status = validateConnectivity(validationReport, true);
	validationReport->rebuiltTileCount = rebuiltCount;
	validationReport->generation = m_generation;

	return status;
}

dtStatus dtTileRebuildCoordinator::validateConnectivity(dtTileRebuildValidationReport* report,
													   const bool computeReachability)
{
	dtTileRebuildValidationReport temporaryReport;
	if (!report)
		report = &temporaryReport;
	else
		memset(report, 0, sizeof(*report));

	if (!m_nav)
		return DT_FAILURE | DT_INVALID_PARAM;

	report->recordCount = m_recordCount;
	report->generation = m_generation;
	for (int index = 0; index < m_recordCount; ++index)
	{
		const dtTileRebuildRecord* record = &m_records[index];
		if (record->flags & DT_TILE_REBUILD_RECORD_PRESENT)
			++report->presentTileCount;
		if (record->flags & DT_TILE_REBUILD_RECORD_DIRTY)
			++report->dirtyCount;
		if (record->flags & DT_TILE_REBUILD_RECORD_DELETED)
			++report->deletedCount;
		report->adjacencyCount += record->neighborCount;
	}

	lockShared();

	const dtNavMesh* nav = m_nav;
	const int maxTiles = nav->getMaxTiles();
	int* tileOffsets = (int*)dtAlloc(sizeof(int) * (maxTiles > 0 ? maxTiles : 1),
									 DT_ALLOC_TEMP);
	if (!tileOffsets)
	{
		unlockShared();
		report->status = DT_FAILURE | DT_OUT_OF_MEMORY;
		return report->status;
	}
	memset(tileOffsets, 0xff, sizeof(int) * maxTiles);

	int totalPolygons = 0;
	for (int slot = 0; slot < maxTiles; ++slot)
	{
		const dtMeshTile* tile = nav->getTile(slot);
		if (tile && tile->header)
		{
			tileOffsets[slot] = totalPolygons;
			totalPolygons += tile->header->polyCount;
		}
	}
	report->polygonCount = totalPolygons;

	unsigned char* visited = (unsigned char*)dtAlloc(totalPolygons > 0 ? totalPolygons : 1,
													DT_ALLOC_TEMP);
	dtPolyRef* queue = (dtPolyRef*)dtAlloc(sizeof(dtPolyRef) * (totalPolygons > 0 ? totalPolygons : 1),
										   DT_ALLOC_TEMP);
	if (!visited || !queue)
	{
		dtFree(visited);
		dtFree(queue);
		dtFree(tileOffsets);
		unlockShared();
		report->status = DT_FAILURE | DT_OUT_OF_MEMORY;
		return report->status;
	}
	memset(visited, 0, totalPolygons > 0 ? totalPolygons : 1);

	int connectedComponents = 0;
	int largestComponent = 0;
	int brokenLinkCount = 0;

	for (int slot = 0; slot < maxTiles; ++slot)
	{
		const dtMeshTile* tile = nav->getTile(slot);
		if (!tile || !tile->header)
			continue;

		const dtPolyRef tileBase = nav->getPolyRefBase(tile);
		for (int startPoly = 0; startPoly < tile->header->polyCount; ++startPoly)
		{
			const int startGlobal = tileOffsets[slot] + startPoly;
			if (visited[startGlobal])
				continue;

			++connectedComponents;
			int componentSize = 0;
			int queueHead = 0;
			int queueTail = 0;
			queue[queueTail++] = tileBase | (dtPolyRef)startPoly;
			visited[startGlobal] = 1;

			while (queueHead < queueTail)
			{
				const dtPolyRef ref = queue[queueHead++];
				unsigned int salt = 0;
				unsigned int currentSlot = 0;
				unsigned int currentPoly = 0;
				nav->decodePolyId(ref, salt, currentSlot, currentPoly);

				const dtMeshTile* currentTile = nav->getTileByRef(ref);
				if (!currentTile || !currentTile->header ||
					currentPoly >= (unsigned int)currentTile->header->polyCount)
				{
					++brokenLinkCount;
					continue;
				}

				const dtPoly* poly = &currentTile->polys[currentPoly];
				++componentSize;

				for (unsigned int linkIndex = poly->firstLink;
					 linkIndex != DT_NULL_LINK;
					 linkIndex = currentTile->links[linkIndex].next)
				{
					const dtPolyRef linkRef = currentTile->links[linkIndex].ref;
					unsigned int linkSalt = 0;
					unsigned int linkSlot = 0;
					unsigned int linkPoly = 0;
					nav->decodePolyId(linkRef, linkSalt, linkSlot, linkPoly);

					const dtMeshTile* targetTile = nav->getTileByRef(linkRef);
					if (!targetTile || !targetTile->header ||
						linkPoly >= (unsigned int)targetTile->header->polyCount ||
						linkSlot >= (unsigned int)maxTiles || tileOffsets[linkSlot] < 0)
					{
						++brokenLinkCount;
						continue;
					}

					const int targetGlobal = tileOffsets[linkSlot] + (int)linkPoly;
					if (!visited[targetGlobal])
					{
						visited[targetGlobal] = 1;
						queue[queueTail++] = linkRef;
					}
				}
			}

			if (componentSize > largestComponent)
				largestComponent = componentSize;
		}
	}

	int seamErrorCount = 0;
	int missingNeighborCount = 0;
	for (int recordIndex = 0; recordIndex < m_recordCount; ++recordIndex)
	{
		const dtTileRebuildRecord* record = &m_records[recordIndex];
		if ((record->flags & DT_TILE_REBUILD_RECORD_PRESENT) == 0)
			continue;

		const dtMeshTile* source = nav->getTileAt(record->x, record->y, record->layer);
		if (!source || !source->header)
			continue;

		for (int neighborIndex = 0; neighborIndex < record->neighborCount; ++neighborIndex)
		{
			const dtTileRebuildNeighbor* neighbor = &record->neighbors[neighborIndex];
			if (neighbor->side < 0 || neighbor->side > 6 || (neighbor->side & 1) != 0)
				continue;

			const dtMeshTile* target = nav->getTileAt(neighbor->x, neighbor->y, neighbor->layer);
			if (!target || !target->header)
			{
				++missingNeighborCount;
				continue;
			}

			const unsigned int targetSlot = nav->decodePolyIdTile(nav->getTileRef(target));
			for (int polyIndex = 0; polyIndex < source->header->polyCount; ++polyIndex)
			{
				const dtPoly* poly = &source->polys[polyIndex];
				for (int edgeIndex = 0; edgeIndex < poly->vertCount; ++edgeIndex)
				{
					const unsigned short neighborData = poly->neis[edgeIndex];
					if ((neighborData & DT_EXT_LINK) == 0 || (neighborData & 0xff) != neighbor->side)
						continue;

					bool seamLinked = false;
					for (unsigned int linkIndex = poly->firstLink;
						 linkIndex != DT_NULL_LINK;
						 linkIndex = source->links[linkIndex].next)
					{
						const dtLink* link = &source->links[linkIndex];
						if (link->edge != (unsigned char)edgeIndex || link->side != (unsigned char)neighbor->side)
							continue;

						unsigned int salt = 0;
						unsigned int linkTileSlot = 0;
						unsigned int linkPolyIndex = 0;
						nav->decodePolyId(link->ref, salt, linkTileSlot, linkPolyIndex);
						if (linkTileSlot == targetSlot)
						{
							seamLinked = true;
							break;
						}
					}

					if (!seamLinked)
						++seamErrorCount;
				}
			}

		}
	}

	dtFree(visited);
	dtFree(queue);
	dtFree(tileOffsets);
	unlockShared();

	report->brokenLinkCount = brokenLinkCount;
	report->seamErrorCount = seamErrorCount;
	report->missingNeighborCount = missingNeighborCount;
	report->connectedComponentCount = computeReachability ? connectedComponents : 0;
	report->largestComponentPolyCount = computeReachability ? largestComponent : 0;

	if (brokenLinkCount > 0 || seamErrorCount > 0)
		report->status = DT_FAILURE | DT_TILE_REBUILD_VALIDATION_FAILED;
	else
		report->status = DT_SUCCESS;

	return report->status;
}

dtTileRebuildCoordinator* dtAllocTileRebuildCoordinator(dtNavMesh* nav)
{
	void* memory = dtAlloc(sizeof(dtTileRebuildCoordinator), DT_ALLOC_PERM);
	if (!memory)
		return 0;

	dtTileRebuildCoordinator* coordinator = new(memory) dtTileRebuildCoordinator();
	if (dtStatusFailed(coordinator->init(nav)))
	{
		coordinator->~dtTileRebuildCoordinator();
		dtFree(coordinator);
		return 0;
	}
	return coordinator;
}

void dtFreeTileRebuildCoordinator(dtTileRebuildCoordinator* coordinator)
{
	if (!coordinator)
		return;
	coordinator->~dtTileRebuildCoordinator();
	dtFree(coordinator);
}
