package main

import "testing"

func TestParseA2Path(t *testing.T) {
	path, err := parseA2Path([]interface{}{
		map[string]interface{}{"t": 0.0, "x": 0.0, "y": 0.0},
		map[string]interface{}{"t_from_start": 2.0, "x": 1.0, "y": 0.5, "yaw": 0.3},
	})
	if err != nil {
		t.Fatal(err)
	}
	if len(path) != 2 || path[1].TFromStart != 2 || path[1].X != 1 || path[1].Y != 0.5 || path[1].Yaw != 0.3 {
		t.Fatalf("unexpected path: %+v", path)
	}

	for _, bad := range []interface{}{
		nil,
		[]interface{}{},
		[]interface{}{map[string]interface{}{"x": 1.0}},
		[]interface{}{map[string]interface{}{"t": 2.0}, map[string]interface{}{"t": 1.0}},
	} {
		if _, err := parseA2Path(bad); err == nil {
			t.Errorf("parseA2Path(%v): expected an error", bad)
		}
	}
}

func TestA2FsmName(t *testing.T) {
	if got := a2FsmName(4); got != "running" {
		t.Errorf("a2FsmName(4) = %q", got)
	}
	if got := a2FsmName(99); got != "unknown_99" {
		t.Errorf("a2FsmName(99) = %q", got)
	}
}
