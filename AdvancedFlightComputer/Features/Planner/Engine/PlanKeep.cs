using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Json.Serialization;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>
/// The solution that a craft flies, kept with its flight so that a save shows the same mission again without a search. The bodies are kept by name, and the porkchop is left out. As text it is kept until
/// the system is there to read it with.
/// </summary>
[JsonConverter(typeof(Converter))]
public sealed class KeptSolution
{
    private sealed record Parts(IReadOnlyList<PlanLeg> Legs, IReadOnlyList<PlanStop> Stops, double Dv, double Penalty, IReadOnlyList<TourWay> Tours);

    private JsonElement? _text;
    // Read on the main thread and by workers. Whoever comes first reads the text, and both would read the same.
    private volatile Tuple<PlanSystem, PlanSolution?>? _known;

    public KeptSolution(PlanSystem system, PlanSolution s) => _known = Tuple.Create<PlanSystem, PlanSolution?>(system, s);

    private KeptSolution(JsonElement text) => _text = text;

    /// <summary>The solution with the bodies of a system, as the answer to its plan. Null when a body is gone or the text is not one of this version.</summary>
    public PlanSolution? In(PlanSystem system, MissionPlan plan)
    {
        if (_known is { } known && ReferenceEquals(known.Item1, system))
            return known.Item2;
        PlanSolution? s = null;
        try
        {
            _text ??= Text();
            if (_text.Value.Deserialize<Parts>(Options(system)) is { Legs: { } legs, Stops: { } stops } p && legs.Count == plan.Last && stops.Count == plan.Events.Count && plan.Events.All(e => system.Has(e.Body)))
            {
                s = new PlanSolution { Plan = plan, Legs = legs, Stops = stops, Dv = p.Dv, Penalty = p.Penalty, Tours = p.Tours ?? Array.Empty<TourWay>() };
                // Only a plan inside its limits is flown. What the flight has moved since does not break them.
                s.Broken = Array.Empty<PlanReading>();
            }
        }
        catch (Exception ex) when (ex is JsonException or NotSupportedException or InvalidOperationException or ArgumentException or KeyNotFoundException)
        {
            s = null;
        }
        _known = Tuple.Create(system, s);
        return s;
    }

    /// <summary>The same with another name for a craft in it.</summary>
    public KeptSolution Renamed(string from, string to)
    {
        static JsonNode? Swap(JsonNode? node, string from, string to) => node switch
        {
            JsonObject o => new JsonObject(o.Select(p => KeyValuePair.Create(p.Key, Swap(p.Value, from, to)))),
            JsonArray a => new JsonArray(a.Select(x => Swap(x, from, to)).ToArray()),
            JsonValue v when v.TryGetValue(out string? name) && name == from => JsonValue.Create(to),
            _ => node?.DeepClone(),
        };
        return new KeptSolution(JsonSerializer.SerializeToElement(Swap(JsonNode.Parse(Text().GetRawText()), from, to)));
    }

    private JsonElement Text() => _text ?? (_known is { Item2: { } s } ? JsonSerializer.SerializeToElement(new Parts(s.Legs, s.Stops, s.Dv, s.Penalty, s.Tours), Options(null)) : default);

    private static JsonSerializerOptions Options(PlanSystem? system) => new()
    {
        IncludeFields = true, IgnoreReadOnlyProperties = true, NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals, DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Converters = { new Bodies(system) },
    };

    private sealed class Bodies(PlanSystem? system) : JsonConverter<PlanBody>
    {
        public override PlanBody Read(ref Utf8JsonReader reader, Type type, JsonSerializerOptions options)
            => reader.GetString() is { } name && system?.Find(name) is { } body ? body : throw new JsonException("a body of the plan is not there");

        public override void Write(Utf8JsonWriter writer, PlanBody value, JsonSerializerOptions options) => writer.WriteStringValue(value.Name);
    }

    private sealed class Converter : JsonConverter<KeptSolution>
    {
        public override KeptSolution Read(ref Utf8JsonReader reader, Type type, JsonSerializerOptions options) => new(JsonElement.ParseValue(ref reader));

        public override void Write(Utf8JsonWriter writer, KeptSolution value, JsonSerializerOptions options) => value.Text().WriteTo(writer);
    }
}
