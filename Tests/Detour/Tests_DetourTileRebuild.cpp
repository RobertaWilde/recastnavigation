#include "DetourTileRebuild.h"

#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"
#include "catch2/catch_amalgamated.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <shared_mutex>
#include <thread>

namespace
{
const float kTileSize = 10.0f;
const unsigned int kClosedSideEast = 1u << 0;
const unsigned int kClosedSideNorth = 1u << 2;
const unsigned int kClosedSideWest = 1u << 4;
const unsigned int kClosedSideSouth = 1u << 6;

unsigned char* createTileData(const int tx, const int ty, const int layer,
							  const int gridWidth, const int gridHeight,
							  const unsigned int closedSideMask, int* outDataSize)
{
	unsigned short vertices[12] = {
		0, 0, 0,
		10, 0, 0,
		10, 0, 10,
		0, 0, 10
	};

	unsigned short polys[8] = {
		0, 1, 2, 3,
		0x800f, 0x800f, 0x800f, 0x800f
	};

	auto edgeMarker = [&](const int side, const int rawPortalNibble) -> unsigned short
	{
		const bool hasNeighbor =
			(side == 0 && tx + 1 < gridWidth) ||
			(side == 2 && ty + 1 < gridHeight) ||
			(side == 4 && tx - 1 >= 0) ||
			(side == 6 && ty - 1 >= 0);
		if (!hasNeighbor || (closedSideMask & (1u << side)) != 0)
			return 0x800f;
		return static_cast<unsigned short>(0x8000 | rawPortalNibble);
	};

	// Polygon edge order: south(z-), east(x+), north(z+), west(x-).
	polys[4 + 0] = edgeMarker(6, 3);
	polys[4 + 1] = edgeMarker(0, 2);
	polys[4 + 2] = edgeMarker(2, 1);
	polys[4 + 3] = edgeMarker(4, 0);

	unsigned short polyFlags[1] = {1};
	unsigned char polyAreas[1] = {0};

	dtNavMeshCreateParams params;
	memset(&params, 0, sizeof(params));
	params.verts = vertices;
	params.vertCount = 4;
	params.polys = polys;
	params.polyFlags = polyFlags;
	params.polyAreas = polyAreas;
	params.polyCount = 1;
	params.nvp = 4;
	params.tileX = tx;
	params.tileY = ty;
	params.tileLayer = layer;
	params.bmin[0] = tx * kTileSize;
	params.bmin[1] = 0.0f;
	params.bmin[2] = ty * kTileSize;
	params.bmax[0] = tx * kTileSize + kTileSize;
	params.bmax[1] = 1.0f;
	params.bmax[2] = ty * kTileSize + kTileSize;
	params.walkableHeight = 2.0f;
	params.walkableRadius = 0.5f;
	params.walkableClimb = 0.5f;
	params.cs = 1.0f;
	params.ch = 1.0f;
	params.buildBvTree = true;

	unsigned char* data = 0;
	int dataSize = 0;
	if (!dtCreateNavMeshData(&params, &data, &dataSize))
		return 0;
	if (outDataSize)
		*outDataSize = dataSize;
	return data;
}

dtNavMesh* createGridNavMesh(const int width, const int height)
{
	dtNavMesh* nav = dtAllocNavMesh();
	if (!nav)
		return 0;

	dtNavMeshParams params;
	memset(&params, 0, sizeof(params));
	params.orig[0] = 0.0f;
	params.orig[1] = 0.0f;
	params.orig[2] = 0.0f;
	params.tileWidth = kTileSize;
	params.tileHeight = kTileSize;
	params.maxTiles = width * height + 16;
	params.maxPolys = 16;

	if (dtStatusFailed(nav->init(&params)))
	{
		dtFreeNavMesh(nav);
		return 0;
	}

	for (int ty = 0; ty < height; ++ty)
	{
		for (int tx = 0; tx < width; ++tx)
		{
			int dataSize = 0;
			unsigned char* data = createTileData(tx, ty, 0, width, height, 0, &dataSize);
			if (!data)
			{
				dtFreeNavMesh(nav);
				return 0;
			}

			dtTileRef tileRef = 0;
			const dtStatus status = nav->addTile(data, dataSize, DT_TILE_FREE_DATA, 0, &tileRef);
			if (dtStatusFailed(status))
			{
				dtFree(data);
				dtFreeNavMesh(nav);
				return 0;
			}
		}
	}

	return nav;
}

const dtTileRebuildNeighbor* findNeighbor(const dtTileRebuildRecord* record,
										  const int x, const int y, const int layer)
{
	if (!record)
		return 0;
	for (int index = 0; index < record->neighborCount; ++index)
	{
		const dtTileRebuildNeighbor* neighbor = &record->neighbors[index];
		if (neighbor->x == x && neighbor->y == y && neighbor->layer == layer)
			return neighbor;
	}
	return 0;
}

bool findPathBetweenTiles(dtNavMesh* nav, const int startX, const int startY,
						  const int endX, const int endY)
{
	dtNavMeshQuery* query = dtAllocNavMeshQuery();
	if (!query || dtStatusFailed(query->init(nav, 4096)))
	{
		dtFreeNavMeshQuery(query);
		return false;
	}

	dtQueryFilter filter;
	const float startPos[3] = {startX * kTileSize + 5.0f, 0.0f, startY * kTileSize + 5.0f};
	const float endPos[3] = {endX * kTileSize + 5.0f, 0.0f, endY * kTileSize + 5.0f};
	const float halfExtents[3] = {5.0f, 2.0f, 5.0f};

	dtPolyRef startRef = 0;
	dtPolyRef endRef = 0;
	if (dtStatusFailed(query->findNearestPoly(startPos, halfExtents, &filter, &startRef, 0)) ||
		dtStatusFailed(query->findNearestPoly(endPos, halfExtents, &filter, &endRef, 0)) ||
		!startRef || !endRef)
	{
		dtFreeNavMeshQuery(query);
		return false;
	}

	dtPolyRef path[64];
	int pathCount = 0;
	const dtStatus status = query->findPath(startRef, endRef, startPos, endPos,
											&filter, path, &pathCount, 64);
	dtFreeNavMeshQuery(query);
	return dtStatusSucceed(status) && pathCount >= 2;
}

struct TileBuilderContext
{
	int width;
	int height;
	unsigned int closedSideMask;
	int callCount;
	int closePairAX;
	int closePairAY;
	int closePairBX;
	int closePairBY;
};

dtStatus testTileBuilder(void* userData, const dtTileRebuildBuildRequest* request,
						 dtTileRebuildBuildResult* result)
{
	TileBuilderContext* context = static_cast<TileBuilderContext*>(userData);
	if (!context || !request || !result)
		return DT_FAILURE | DT_INVALID_PARAM;

	unsigned int closedMask = context->closedSideMask;
	if (request->x == context->closePairAX && request->y == context->closePairAY)
		closedMask |= kClosedSideNorth;
	if (request->x == context->closePairBX && request->y == context->closePairBY)
		closedMask |= kClosedSideSouth;

	result->data = createTileData(request->x, request->y, request->layer,
								  context->width, context->height,
								  closedMask, &result->dataSize);
	if (!result->data)
		return DT_FAILURE | DT_OUT_OF_MEMORY;
	result->flags = DT_TILE_FREE_DATA;
	++context->callCount;
	return DT_SUCCESS;
}

struct QueryLockState
{
	std::shared_mutex mutex;
	std::atomic<bool> stop{false};
	std::atomic<int> queryCount{0};
	std::atomic<int> failureCount{0};
};

void lockSharedCallback(void* userData)
{
	static_cast<QueryLockState*>(userData)->mutex.lock_shared();
}

void unlockSharedCallback(void* userData)
{
	static_cast<QueryLockState*>(userData)->mutex.unlock_shared();
}

void lockExclusiveCallback(void* userData)
{
	static_cast<QueryLockState*>(userData)->mutex.lock();
}

void unlockExclusiveCallback(void* userData)
{
	static_cast<QueryLockState*>(userData)->mutex.unlock();
}
} // namespace

TEST_CASE("tile rebuild table records boundary dirty tile and seams")
{
	dtNavMesh* nav = createGridNavMesh(3, 3);
	REQUIRE(nav != 0);
	dtTileRebuildCoordinator* coordinator = dtAllocTileRebuildCoordinator(nav);
	REQUIRE(coordinator != 0);

	dtTileRebuildValidationReport report;
	REQUIRE(dtStatusSucceed(coordinator->validateConnectivity(&report, true)));
	REQUIRE(report.recordCount == 9);
	REQUIRE(report.presentTileCount == 9);
	REQUIRE(report.seamErrorCount == 0);
	REQUIRE(report.brokenLinkCount == 0);
	REQUIRE(report.connectedComponentCount == 1);

	const dtTileRebuildRecord* cornerBefore = coordinator->findRecord(0, 0, 0);
	REQUIRE(cornerBefore != 0);
	const dtTileRef preservedRef = cornerBefore->tileRef;
	const unsigned int previousGeneration = cornerBefore->rebuildGeneration;

	REQUIRE(dtStatusSucceed(coordinator->markDirty(0, 0, 0)));
	REQUIRE(coordinator->isDirty(0, 0, 0));

	int dataSize = 0;
	unsigned char* data = createTileData(0, 0, 0, 3, 3, 0, &dataSize);
	REQUIRE(data != 0);
	REQUIRE(dtStatusSucceed(coordinator->rebuildTileData(
		0, 0, 0, data, dataSize, DT_TILE_FREE_DATA, &report)));

	const dtTileRebuildRecord* cornerAfter = coordinator->findRecord(0, 0, 0);
	REQUIRE(cornerAfter != 0);
	REQUIRE(!coordinator->isDirty(0, 0, 0));
	REQUIRE((cornerAfter->flags & DT_TILE_REBUILD_RECORD_PRESENT) != 0);
	REQUIRE(cornerAfter->tileRef == preservedRef);
	REQUIRE(cornerAfter->rebuildGeneration == previousGeneration + 1);
	REQUIRE(coordinator->getGeneration() == 1);

	const dtTileRebuildNeighbor* east = findNeighbor(cornerAfter, 1, 0, 0);
	const dtTileRebuildNeighbor* north = findNeighbor(cornerAfter, 0, 1, 0);
	const dtTileRebuildNeighbor* westOutside = findNeighbor(cornerAfter, -1, 0, 0);
	const dtTileRebuildNeighbor* southOutside = findNeighbor(cornerAfter, 0, -1, 0);
	REQUIRE(east != 0);
	REQUIRE(north != 0);
	REQUIRE(westOutside != 0);
	REQUIRE(southOutside != 0);
	REQUIRE((east->flags & DT_TILE_REBUILD_NEIGHBOR_PORTAL) != 0);
	REQUIRE((east->flags & DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL) != 0);
	REQUIRE((north->flags & DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL) != 0);
	REQUIRE(east->outgoingLinkCount > 0);
	REQUIRE(east->incomingLinkCount > 0);
	REQUIRE(westOutside->tileRef == 0);
	REQUIRE(southOutside->tileRef == 0);
	REQUIRE((westOutside->flags &
			 (DT_TILE_REBUILD_NEIGHBOR_OUT_LINK | DT_TILE_REBUILD_NEIGHBOR_IN_LINK |
			  DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL)) == 0);

	REQUIRE(dtStatusSucceed(coordinator->validateConnectivity(&report, true)));
	REQUIRE(report.seamErrorCount == 0);
	REQUIRE(report.brokenLinkCount == 0);
	REQUIRE(report.connectedComponentCount == 1);
	REQUIRE(findPathBetweenTiles(nav, 0, 0, 2, 2));

	dtFreeTileRebuildCoordinator(coordinator);
	dtFreeNavMesh(nav);
}

TEST_CASE("adjacent dirty tiles are rebuilt and seams are updated together")
{
	dtNavMesh* nav = createGridNavMesh(3, 3);
	REQUIRE(nav != 0);
	dtTileRebuildCoordinator* coordinator = dtAllocTileRebuildCoordinator(nav);
	REQUIRE(coordinator != 0);

	TileBuilderContext context = {3, 3, 0, 0, -1, -1, -1, -1};
	dtTileRebuildValidationReport report;

	REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 1, 0)));
	REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 2, 0)));
	REQUIRE(coordinator->getDirtyCount() == 2);

	REQUIRE(dtStatusSucceed(coordinator->rebuildDirtyTiles(testTileBuilder, &context, &report)));
	REQUIRE(context.callCount == 2);
	REQUIRE(report.rebuiltTileCount == 2);
	REQUIRE(report.seamErrorCount == 0);
	REQUIRE(report.brokenLinkCount == 0);
	REQUIRE(report.connectedComponentCount == 1);
	REQUIRE(coordinator->getDirtyCount() == 0);

	const dtTileRebuildRecord* center = coordinator->findRecord(1, 1, 0);
	const dtTileRebuildRecord* north = coordinator->findRecord(1, 2, 0);
	REQUIRE(center != 0);
	REQUIRE(north != 0);
	const dtTileRebuildNeighbor* sharedFromCenter = findNeighbor(center, 1, 2, 0);
	const dtTileRebuildNeighbor* sharedFromNorth = findNeighbor(north, 1, 1, 0);
	REQUIRE(sharedFromCenter != 0);
	REQUIRE(sharedFromNorth != 0);
	REQUIRE((sharedFromCenter->flags & DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL) != 0);
	REQUIRE((sharedFromNorth->flags & DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL) != 0);
	REQUIRE(center->rebuildGeneration != 0);
	REQUIRE(north->rebuildGeneration > center->rebuildGeneration);
	REQUIRE(findPathBetweenTiles(nav, 1, 1, 1, 2));

	// Both adjacent tiles change the shared seam from portal to blocked terrain.
	context.closedSideMask = 0;
	context.closePairAX = 1;
	context.closePairAY = 1;
	context.closePairBX = 1;
	context.closePairBY = 2;
	REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 1, 0)));
	REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 2, 0)));
	REQUIRE(dtStatusSucceed(coordinator->rebuildDirtyTiles(testTileBuilder, &context, &report)));
	REQUIRE(report.seamErrorCount == 0);
	REQUIRE(report.brokenLinkCount == 0);
	REQUIRE(report.connectedComponentCount == 1);

	const dtTileRebuildRecord* centerClosed = coordinator->findRecord(1, 1, 0);
	const dtTileRebuildRecord* northClosed = coordinator->findRecord(1, 2, 0);
	const dtTileRebuildNeighbor* closedFromCenter = findNeighbor(centerClosed, 1, 2, 0);
	const dtTileRebuildNeighbor* closedFromNorth = findNeighbor(northClosed, 1, 1, 0);
	REQUIRE(closedFromCenter->outgoingLinkCount == 0);
	REQUIRE(closedFromCenter->incomingLinkCount == 0);
	REQUIRE(closedFromNorth->outgoingLinkCount == 0);
	REQUIRE(closedFromNorth->incomingLinkCount == 0);
	REQUIRE(findPathBetweenTiles(nav, 1, 1, 1, 2));

	// Restore the open seam in another simultaneous dirty batch.
	context.closedSideMask = 0;
	context.closePairAX = -1;
	context.closePairAY = -1;
	context.closePairBX = -1;
	context.closePairBY = -1;
	REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 1, 0)));
	REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 2, 0)));
	REQUIRE(dtStatusSucceed(coordinator->rebuildDirtyTiles(testTileBuilder, &context, &report)));
	REQUIRE(report.connectedComponentCount == 1);
	const dtTileRebuildNeighbor* restored =
		findNeighbor(coordinator->findRecord(1, 1, 0), 1, 2, 0);
	REQUIRE((restored->flags & DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL) != 0);
	REQUIRE(findPathBetweenTiles(nav, 1, 1, 1, 2));

	dtFreeTileRebuildCoordinator(coordinator);
	dtFreeNavMesh(nav);
}

TEST_CASE("queries continue while rebuild commits under shared lock")
{
	dtNavMesh* nav = createGridNavMesh(3, 3);
	REQUIRE(nav != 0);
	dtTileRebuildCoordinator* coordinator = dtAllocTileRebuildCoordinator(nav);
	REQUIRE(coordinator != 0);

	QueryLockState lockState;
	dtTileRebuildLockCallbacks callbacks;
	memset(&callbacks, 0, sizeof(callbacks));
	callbacks.userData = &lockState;
	callbacks.lockShared = lockSharedCallback;
	callbacks.unlockShared = unlockSharedCallback;
	callbacks.lockExclusive = lockExclusiveCallback;
	callbacks.unlockExclusive = unlockExclusiveCallback;
	coordinator->setLockCallbacks(&callbacks);

	std::thread queryThread([&]()
	{
		dtNavMeshQuery* query = dtAllocNavMeshQuery();
		if (!query || dtStatusFailed(query->init(nav, 2048)))
		{
			lockState.failureCount++;
			if (query)
				dtFreeNavMeshQuery(query);
			return;
		}

		dtQueryFilter filter;
		while (!lockState.stop.load(std::memory_order_acquire))
		{
			for (int ty = 0; ty < 3; ++ty)
			{
				for (int tx = 0; tx < 3; ++tx)
				{
					dtTileRebuildCoordinator::QueryGuard guard(coordinator);
					const float center[3] = {tx * kTileSize + 5.0f, 0.0f, ty * kTileSize + 5.0f};
					const float halfExtents[3] = {5.0f, 2.0f, 5.0f};
					dtPolyRef nearestRef = 0;
					const dtStatus status = query->findNearestPoly(
						center, halfExtents, &filter, &nearestRef, 0);
					lockState.queryCount.fetch_add(1, std::memory_order_relaxed);
					if (dtStatusFailed(status) || nearestRef == 0)
						lockState.failureCount.fetch_add(1, std::memory_order_relaxed);
				}
			}
		}
		dtFreeNavMeshQuery(query);
	});

	for (int waitIteration = 0; waitIteration < 10000; ++waitIteration)
	{
		if (lockState.queryCount.load(std::memory_order_acquire) > 0 ||
			lockState.failureCount.load(std::memory_order_acquire) > 0)
		{
			break;
		}
		std::this_thread::sleep_for(std::chrono::microseconds(100));
	}
	REQUIRE(lockState.queryCount.load() > 0);

	for (int iteration = 0; iteration < 100; ++iteration)
	{
		REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 1, 0)));
		int dataSize = 0;
		unsigned char* data = createTileData(1, 1, 0, 3, 3, 0, &dataSize);
		REQUIRE(data != 0);
		REQUIRE(dtStatusSucceed(coordinator->rebuildTileData(
			1, 1, 0, data, dataSize, DT_TILE_FREE_DATA, 0)));
	}

	const int queryCountAfterRebuilds = lockState.queryCount.load();

	lockState.stop.store(true, std::memory_order_release);
	queryThread.join();
	coordinator->setLockCallbacks(0);

	REQUIRE(lockState.queryCount.load() > 0);
	REQUIRE(lockState.queryCount.load() >= queryCountAfterRebuilds);
	REQUIRE(lockState.failureCount.load() == 0);

	dtTileRebuildValidationReport report;
	REQUIRE(dtStatusSucceed(coordinator->validateConnectivity(&report, true)));
	REQUIRE(report.seamErrorCount == 0);
	REQUIRE(report.brokenLinkCount == 0);
	REQUIRE(report.connectedComponentCount == 1);

	dtFreeTileRebuildCoordinator(coordinator);
	dtFreeNavMesh(nav);
}

TEST_CASE("deleted tile removes seams and dirty deletion is reconciled")
{
	SECTION("coordinator deletes a boundary tile")
	{
		dtNavMesh* nav = createGridNavMesh(3, 3);
		REQUIRE(nav != 0);
		dtTileRebuildCoordinator* coordinator = dtAllocTileRebuildCoordinator(nav);
		REQUIRE(coordinator != 0);

		unsigned char* removedData = 0;
		int removedDataSize = 0;
		REQUIRE(dtStatusSucceed(coordinator->removeTileAt(
			0, 0, 0, &removedData, &removedDataSize)));
		REQUIRE(removedData == 0);
		REQUIRE(removedDataSize == 0);
		REQUIRE(nav->getTileAt(0, 0, 0) == 0);

		const dtTileRebuildRecord* deleted = coordinator->findRecord(0, 0, 0);
		REQUIRE(deleted != 0);
		REQUIRE((deleted->flags & DT_TILE_REBUILD_RECORD_PRESENT) == 0);
		REQUIRE((deleted->flags & DT_TILE_REBUILD_RECORD_DELETED) != 0);

		const dtTileRebuildRecord* eastNeighbor = coordinator->findRecord(1, 0, 0);
		const dtTileRebuildRecord* northNeighbor = coordinator->findRecord(0, 1, 0);
		REQUIRE(eastNeighbor != 0);
		REQUIRE(northNeighbor != 0);
		const dtTileRebuildNeighbor* westOfEast = findNeighbor(eastNeighbor, 0, 0, 0);
		const dtTileRebuildNeighbor* southOfNorth = findNeighbor(northNeighbor, 0, 0, 0);
		REQUIRE(westOfEast != 0);
		REQUIRE(southOfNorth != 0);
		REQUIRE(westOfEast->outgoingLinkCount == 0);
		REQUIRE(westOfEast->incomingLinkCount == 0);
		REQUIRE(southOfNorth->outgoingLinkCount == 0);
		REQUIRE(southOfNorth->incomingLinkCount == 0);

		dtTileRebuildValidationReport report;
		REQUIRE(dtStatusSucceed(coordinator->validateConnectivity(&report, true)));
		REQUIRE(report.deletedCount == 1);
		REQUIRE(report.seamErrorCount == 0);
		REQUIRE(report.brokenLinkCount == 0);
		REQUIRE(report.connectedComponentCount == 1);
		REQUIRE(findPathBetweenTiles(nav, 1, 0, 2, 2));

		dtFreeTileRebuildCoordinator(coordinator);
		dtFreeNavMesh(nav);
	}

	SECTION("dirty tile is removed directly before batch rebuild")
	{
		dtNavMesh* nav = createGridNavMesh(2, 2);
		REQUIRE(nav != 0);
		dtTileRebuildCoordinator* coordinator = dtAllocTileRebuildCoordinator(nav);
		REQUIRE(coordinator != 0);

		REQUIRE(dtStatusSucceed(coordinator->markDirty(1, 0, 0)));
		const dtTileRef tileRef = nav->getTileRefAt(1, 0, 0);
		REQUIRE(tileRef != 0);
		REQUIRE(dtStatusSucceed(nav->removeTile(tileRef, 0, 0)));
		REQUIRE(nav->getTileAt(1, 0, 0) == 0);

		TileBuilderContext context = {2, 2, 0, 0, -1, -1, -1, -1};
		dtTileRebuildValidationReport report;
		REQUIRE(dtStatusSucceed(coordinator->rebuildDirtyTiles(testTileBuilder, &context, &report)));
		REQUIRE(context.callCount == 1);
		REQUIRE(nav->getTileAt(1, 0, 0) != 0);
		REQUIRE(!coordinator->isDirty(1, 0, 0));
		REQUIRE(report.seamErrorCount == 0);
		REQUIRE(report.brokenLinkCount == 0);
		REQUIRE(report.connectedComponentCount == 1);
		REQUIRE(findPathBetweenTiles(nav, 0, 0, 1, 1));

		dtFreeTileRebuildCoordinator(coordinator);
		dtFreeNavMesh(nav);
	}
}

TEST_CASE("single tile rebuild satisfies 20 ms budget")
{
	dtNavMesh* nav = createGridNavMesh(5, 5);
	REQUIRE(nav != 0);
	dtTileRebuildCoordinator* coordinator = dtAllocTileRebuildCoordinator(nav);
	REQUIRE(coordinator != 0);

	for (int warmup = 0; warmup < 3; ++warmup)
	{
		int dataSize = 0;
		unsigned char* data = createTileData(2, 2, 0, 5, 5, 0, &dataSize);
		REQUIRE(data != 0);
		REQUIRE(dtStatusSucceed(coordinator->rebuildTileData(
			2, 2, 0, data, dataSize, DT_TILE_FREE_DATA, 0)));
	}

	double maximumMilliseconds = 0.0;
	double totalMilliseconds = 0.0;
	const int iterations = 30;
	for (int iteration = 0; iteration < iterations; ++iteration)
	{
		const auto start = std::chrono::steady_clock::now();
		int dataSize = 0;
		unsigned char* data = createTileData(2, 2, 0, 5, 5, 0, &dataSize);
		REQUIRE(data != 0);
		const dtStatus status = coordinator->rebuildTileData(
			2, 2, 0, data, dataSize, DT_TILE_FREE_DATA, 0);
		const auto finish = std::chrono::steady_clock::now();
		REQUIRE(dtStatusSucceed(status));

		const double milliseconds =
			std::chrono::duration<double, std::milli>(finish - start).count();
		totalMilliseconds += milliseconds;
		if (milliseconds > maximumMilliseconds)
			maximumMilliseconds = milliseconds;
		REQUIRE(milliseconds < 20.0);
	}

	INFO("average rebuild ms: " << totalMilliseconds / iterations
							  << ", maximum rebuild ms: " << maximumMilliseconds);
	REQUIRE(maximumMilliseconds < 20.0);

	dtTileRebuildValidationReport report;
	REQUIRE(dtStatusSucceed(coordinator->validateConnectivity(&report, true)));
	REQUIRE(report.connectedComponentCount == 1);

	dtFreeTileRebuildCoordinator(coordinator);
	dtFreeNavMesh(nav);
}
