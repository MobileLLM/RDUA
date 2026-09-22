import json

from byorobotsim.envs import (
    list_available_modules,
    view_dsl_schema,
    view_workspace_dsl,
)

print(view_dsl_schema("robot"))
print(view_dsl_schema("mount"))
print(json.dumps(list_available_modules(), indent=4))

# Replace with the workspace and fixed layout/style selected for this run.
documents = view_workspace_dsl("room_with_door", "layout01", "style01")
print(documents["layout"])
print(documents["style"])