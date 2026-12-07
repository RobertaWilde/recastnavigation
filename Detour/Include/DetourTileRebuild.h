#ifndef DETOURTILEREBUILD_H
#define DETOURTILEREBUILD_H

#include "DetourNavMesh.h"
#include "DetourStatus.h"

/// Maximum number of grid/layer adjacency entries stored for one tile record.
static const int DT_TILE_REBUILD_MAX_NEIGHBORS = 16;

/// Additional status detail returned when post-rebuild seam validation fails.
static const unsigned int DT_TILE_REBUILD_VALIDATION_FAILED = 1u << 8;

/// Record flags for one tile in the rebuild table.
enum dtTileRebuildRecordFlags
{
	DT_TILE_REBUILD_RECORD_PRESENT = 0x01,		///< The tile currently exists in dtNavMesh.
	DT_TILE_REBUILD_RECORD_DIRTY = 0x02,		///< The tile must be rebuilt.
	DT_TILE_REBUILD_RECORD_REBUILDING = 0x04,	///< A commit is in progress for this record.
	DT_TILE_REBUILD_RECORD_DELETED = 0x08,		///< The tile was removed from the navigation mesh.
	DT_TILE_REBUILD_RECORD_VALIDATED = 0x10		///< The last local seam check passed.
};

/// Flags describing one adjacency relation in a tile record.
enum dtTileRebuildNeighborFlags
{
	DT_TILE_REBUILD_NEIGHBOR_GRID = 0x01,			///< The coordinate is a grid/layer neighbor.
	DT_TILE_REBUILD_NEIGHBOR_PORTAL = 0x02,			///< The source tile has a portal edge on this side.
	DT_TILE_REBUILD_NEIGHBOR_OUT_LINK = 0x04,		///< The source has links to the neighbor tile.
	DT_TILE_REBUILD_NEIGHBOR_IN_LINK = 0x08,		///< The neighbor has links back to the source tile.
	DT_TILE_REBUILD_NEIGHBOR_BIDIRECTIONAL = 0x10	///< Both directions of the seam are linked.
};

/// One directed adjacency relation stored in a dtTileRebuildRecord.
struct dtTileRebuildNeighbor
{
	int x;						///< Neighbor tile x coordinate.
	int y;						///< Neighbor tile y coordinate. (World z in Detour tile space.)
	int layer;					///< Neighbor tile layer.
	int side;					///< Detour tile side, 0..7 for grid neighbors, 8 for another layer.
	int recordIndex;			///< Index of the neighbor record, or -1 if it is not in the table.
	dtTileRef tileRef;			///< Current neighbor tile reference, or zero when absent.
	unsigned int flags;			///< Combination of dtTileRebuildNeighborFlags.
	unsigned int generation;	///< Rebuild generation of the neighbor record.
	int outgoingLinkCount;		///< Links from this tile to the neighbor tile.
	int incomingLinkCount;		///< Links from the neighbor tile to this tile.
};

/// The required tile table row: tile identity, dirty marker, adjacency and rebuild generation.
struct dtTileRebuildRecord
{
	int x;							///< Tile grid x coordinate.
	int y;							///< Tile grid y coordinate.
	int layer;						///< Tile layer.
	int slot;						///< dtNavMesh internal tile slot.
	dtTileRef tileRef;				///< Current dtTileRef.
	unsigned int salt;				///< Current tile salt.
	unsigned int flags;				///< Combination of dtTileRebuildRecordFlags.
	unsigned int dirtyGeneration;	///< Sequence number of the latest dirty request.
	unsigned int rebuildGeneration;	///< Generation committed by the latest successful rebuild.
	unsigned int attemptCount;		///< Number of commit attempts for this row.
	int neighborCount;				///< Number of valid entries in neighbors.
	dtTileRebuildNeighbor neighbors[DT_TILE_REBUILD_MAX_NEIGHBORS];
};

/// Result of connectivity and seam validation.
struct dtTileRebuildValidationReport
{
	dtStatus status;					///< DT_SUCCESS when structural validation passes.
	int recordCount;					///< Number of rows in the rebuild table.
	int presentTileCount;				///< Number of rows backed by a current dtMeshTile.
	int dirtyCount;						///< Number of rows still marked dirty.
	int deletedCount;					///< Number of rows whose tile was deleted.
	int adjacencyCount;					///< Number of stored directed adjacency entries.
	int seamErrorCount;					///< Missing or one-sided portal seams.
	int brokenLinkCount;				///< Links whose polygon reference does not resolve.
	int missingNeighborCount;			///< Grid relations whose neighbor tile is absent.
	int polygonCount;					///< Total polygons scanned in present tiles.
	int connectedComponentCount;		///< Graph components found by link traversal.
	int largestComponentPolyCount;		///< Polygon count in the largest connected component.
	int rebuiltTileCount;				///< Tiles committed by the last batch operation.
	unsigned int generation;			///< Coordinator rebuild generation.
};

/// Data produced by the application's Recast tile build callback.
struct dtTileRebuildBuildResult
{
	unsigned char* data;	///< Tile data allocated with dtAlloc()/dtCreateNavMeshData().
	int dataSize;			///< Size of data in bytes.
	int flags;				///< dtTileFlags, usually DT_TILE_FREE_DATA for coordinator-owned tiles.
};

/// Request passed to a tile builder callback.
struct dtTileRebuildBuildRequest
{
	int x;							///< Tile grid x coordinate.
	int y;							///< Tile grid y coordinate.
	int layer;						///< Tile layer.
	unsigned int generation;		///< Generation that will be committed for this tile.
	unsigned int attempt;			///< Attempt number for this row.
	const dtTileRebuildRecord* record;	///< Current table row.
};

/// Builds one changed tile from the application's terrain/Recast pipeline.
/// @return DT_SUCCESS and fills result on success; a failure status otherwise.
typedef dtStatus (*dtTileRebuildBuilderFn)(void* userData,
										   const dtTileRebuildBuildRequest* request,
										   dtTileRebuildBuildResult* result);

/// Optional reader/writer lock callbacks used to synchronize queries with commits.
struct dtTileRebuildLockCallbacks
{
	void* userData;
	void (*lockShared)(void* userData);
	void (*unlockShared)(void* userData);
	void (*lockExclusive)(void* userData);
	void (*unlockExclusive)(void* userData);
};

/// Local, dirty-tile driven navigation mesh rebuild coordinator.
///
/// The coordinator keeps an explicit table of tile rows. Each row contains the
/// tile coordinate/reference, dirty state, cached adjacency relations and the
/// monotonic rebuild generation. Rebuilding a row replaces only that dtNavMesh
/// tile; dtNavMesh reconnects the affected borders and cross-tile links. The
/// coordinator then validates reference integrity and bidirectional seams.
///
/// Query threads should hold dtTileRebuildCoordinator::QueryGuard around a
/// complete dtNavMeshQuery operation when lock callbacks are installed. Rebuild
/// calls are intended to be serialized by the game/network update thread.
class dtTileRebuildCoordinator
{
public:
	dtTileRebuildCoordinator();
	~dtTileRebuildCoordinator();

	/// Attaches the coordinator to a navigation mesh and builds the initial table.
	dtStatus init(dtNavMesh* nav);

	/// Returns the attached navigation mesh.
	dtNavMesh* getNavMesh() const;

	/// Rebuilds all table rows from the current dtNavMesh tile set and adjacency.
	dtStatus syncTable();

	/// Table access. Rows and neighbor arrays are owned by the coordinator.
	int getRecordCount() const;
	const dtTileRebuildRecord* getRecord(int index) const;
	const dtTileRebuildRecord* findRecord(int x, int y, int layer) const;
	int findRecordIndex(int x, int y, int layer) const;

	/// Dirty marker management. A coordinate without a loaded tile is retained
	/// as a pending row so a new tile can be published at that location.
	dtStatus markDirty(int x, int y, int layer);
	dtStatus markDirtyTile(dtTileRef ref);
	dtStatus clearDirty(int x, int y, int layer);
	int getDirtyCount() const;
	bool isDirty(int x, int y, int layer) const;

	/// Removes a tile through both dtNavMesh and the rebuild table.
	dtStatus removeTileAt(int x, int y, int layer,
						 unsigned char** data = 0, int* dataSize = 0);
	dtStatus removeTileRef(dtTileRef ref,
						   unsigned char** data = 0, int* dataSize = 0);

	/// Rebuilds every dirty row using builder. New tile data is generated outside
	/// the commit lock, then each replacement is published and seam-reconnected.
	dtStatus rebuildDirtyTiles(dtTileRebuildBuilderFn builder, void* userData,
							   dtTileRebuildValidationReport* report = 0);

	/// Publishes caller-provided tile data for one coordinate.
	dtStatus rebuildTileData(int x, int y, int layer,
							 unsigned char* data, int dataSize, int flags,
							 dtTileRebuildValidationReport* report = 0);

	/// Publishes a prepared build result for an existing table row.
	dtStatus rebuildRecord(int recordIndex, const dtTileRebuildBuildResult* result,
						   dtTileRebuildValidationReport* report = 0);

	/// Validates all link references, required portal seams and graph reachability.
	dtStatus validateConnectivity(dtTileRebuildValidationReport* report = 0,
								  bool computeReachability = true);

	/// Installs optional query/commit synchronization callbacks.
	void setLockCallbacks(const dtTileRebuildLockCallbacks* callbacks);
	void lockShared() const;
	void unlockShared() const;
	void lockExclusive();
	void unlockExclusive();

	/// Monotonic successful tile commit generation.
	unsigned int getGeneration() const;

	/// RAII shared-lock guard for query threads.
	class QueryGuard
	{
	public:
		explicit QueryGuard(const dtTileRebuildCoordinator* coordinator)
			: m_coordinator(coordinator)
		{
			if (m_coordinator)
				m_coordinator->lockShared();
		}

		~QueryGuard()
		{
			if (m_coordinator)
				m_coordinator->unlockShared();
		}

	private:
		const dtTileRebuildCoordinator* m_coordinator;
	};

private:
	dtTileRebuildCoordinator(const dtTileRebuildCoordinator&);
	dtTileRebuildCoordinator& operator=(const dtTileRebuildCoordinator&);

	dtStatus ensureRecordCapacity(int required);
	int addRecord(int x, int y, int layer);
	dtTileRebuildRecord* findRecordMutable(int x, int y, int layer);
	void refreshNeighbors(dtTileRebuildRecord* record);
	void refreshAllNeighbors();
	dtStatus commitRecordLocked(int recordIndex, const dtTileRebuildBuildResult* result);
	void validateRecordLocked(int recordIndex, dtTileRebuildValidationReport* report) const;

	dtNavMesh* m_nav;
	dtTileRebuildRecord* m_records;
	int m_recordCount;
	int m_recordCapacity;
	unsigned int m_generation;
	unsigned int m_dirtySequence;
	dtTileRebuildLockCallbacks m_locks;
};

/// Allocates and initializes a rebuild coordinator using the Detour allocator.
dtTileRebuildCoordinator* dtAllocTileRebuildCoordinator(dtNavMesh* nav);

/// Destroys and frees a rebuild coordinator. The attached navigation mesh is
/// not destroyed.
void dtFreeTileRebuildCoordinator(dtTileRebuildCoordinator* coordinator);

#endif // DETOURTILEREBUILD_H
