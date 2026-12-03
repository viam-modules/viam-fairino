package viamfairino

import (
	"strconv"
	"strings"
	"testing"

	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

// RDK bug: Mesh.ToProtobuf sends an STL-loaded mesh's raw STL bytes labeled as PLY, which goply can't parse.
func TestGeometryProtoRoundTrip(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", ".")
	model, err := makeModelFrame("fairino", ModelFR5WML, true, nil)
	if err != nil {
		t.Fatalf("makeModelFrame: %v", err)
	}

	zeroInputs := make([]referenceframe.Input, len(model.DoF()))
	gif, err := model.Geometries(zeroInputs)
	if err != nil {
		t.Fatalf("Geometries: %v", err)
	}

	geoms := gif.Geometries()
	if len(geoms) == 0 {
		t.Fatal("Geometries returned no geometries at zero pose")
	}

	sawRawBug := false
	for _, g := range geoms {
		if _, isMesh := g.(*spatialmath.Mesh); !isMesh {
			continue
		}

		rawMesh := g.ToProtobuf().GetMesh()
		info := inspectPLY(rawMesh.Mesh)
		t.Logf("%s: raw model geometry: content_type=%q bytes=%d header declares vertex=%d face=%d, found %d actual data lines",
			g.Label(), rawMesh.ContentType, len(rawMesh.Mesh), info.declaredVerts, info.declaredFaces, info.dataLines)

		if _, err := spatialmath.NewMeshFromProto(spatialmath.NewZeroPose(), rawMesh, g.Label()); err != nil {
			sawRawBug = true
			t.Logf("%s: raw model geometry round-trip fails as expected (RDK bug): %v", g.Label(), err)
		}

		fixed := rebuildMeshForPLYBug(g)
		fixedProto := fixed.ToProtobuf().GetMesh()
		if _, err := spatialmath.NewMeshFromProto(spatialmath.NewZeroPose(), fixedProto, g.Label()); err != nil {
			t.Errorf("%s: rebuildMeshForPLYBug did NOT fix the round-trip: %v", g.Label(), err)
		}
	}

	if !sawRawBug {
		t.Log("NOTE: none of the raw model geometries exhibited the PLY bug — either RDK fixed it upstream " +
			"(check whether rebuildMeshForPLYBug/this test's diagnostics are still needed) or something else changed.")
	}
}

type plyInfo struct {
	declaredVerts, declaredFaces, dataLines, headerLines, maxLineLen int
}

// Parses by hand because goply's own parser is what's under test.
func inspectPLY(data []byte) plyInfo {
	var info plyInfo
	lines := strings.Split(string(data), "\n")
	inHeader := true
	for _, line := range lines {
		if len(line) > info.maxLineLen {
			info.maxLineLen = len(line)
		}
		if inHeader {
			info.headerLines++
			fields := strings.Fields(line)
			if len(fields) == 0 {
				continue
			}
			switch {
			case fields[0] == "element" && len(fields) >= 3 && fields[1] == "vertex":
				info.declaredVerts, _ = strconv.Atoi(fields[2])
			case fields[0] == "element" && len(fields) >= 3 && fields[1] == "face":
				info.declaredFaces, _ = strconv.Atoi(fields[2])
			case fields[0] == "end_header":
				inHeader = false
			}
			continue
		}
		if strings.TrimSpace(line) != "" {
			info.dataLines++
		}
	}
	return info
}
