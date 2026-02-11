#ifndef ANYANGLE_SEARCH_ANYA_EXPANSION_POLICY_H
#define ANYANGLE_SEARCH_ANYA_EXPANSION_POLICY_H

//
// anya_expansion_policy.h
//
// TBD
//
// @author: Ryan Hechenberger
// @created: 2026-02-11
//

#include <warthog/search/gridmap_expansion_policy.h>
#include <warthog/util/template.h>

#include <array>
#include <memory>

namespace anyangle::search
{

/// @brief generates successor nodes for use in anya
///
/// TBD
class anya_expansion_policy_base : public warthog::search::gridmap_expansion_policy_base
{
public:
	constexpr static int chunk_bits = 12;
	using node_chunk = std::array<warthog::search::search_node, 1 << chunk_bits>;

	// void
	// expand(
	//     warthog::search::search_node* current,
	//     warthog::search::search_problem_instance* pi) override;

	// warthog::search::search_node*
	// generate_start_node(warthog::search::search_problem_instance* pi) override;

	// warthog::search::search_node*
	// generate_target_node(
	//     warthog::search::search_problem_instance* pi) override;

	// size_t
	// mem() override
	// {
	// 	return gridmap_expansion_policy_base::mem();
	// }

	warthog::search::search_node* new_node()
	{
		if (m_node_at >= (m_chunks_size << chunk_bits))
		{
			chunks_resize((m_node_at >> chunk_bits) + 2);
		}
		return get_node(m_node_at++);
	}
	warthog::search::search_node* get_node(uint32_t i)
	{
		assert(i < (m_chunks_size << chunk_bits));
		return m_chunks[i >> chunk_bits][i & ((1u << chunk_bits)-1)];
	}

protected:
	void chunks_resize(uint32_t raise)
	{
		if (raise != m_chunks_size) {
			auto new_chunk = std::make_unique<std::unique_ptr<node_chunk>[]>(raise);
			if (m_chunks) { // move old to new, up to raise if smaller
				std::move(m_chunks.get(), m_chunks.get() + std::min(m_chunks_size, raise), new_chunk.get());
			}
			for (uint32_t i = m_chunks_size; i < raise; ++i) {
				new_chunk[i] = std::make_unique<node_chunk>();
			}
			m_chunks = std::move(new_chunk);
			m_chunks_size = raise;
		}
	}

private:
	std::unique_ptr<std::unique_ptr<node_chunk>[]> m_chunks;
	uint32_t m_chunks_size = 0;
	uint32_t m_node_at = 0;
};

class anya_expansion_policy : public anya_expansion_policy_base
{
	void
	expand(
	    warthog::search::search_node* current,
	    warthog::search::search_problem_instance* pi) override;

	warthog::search::search_node*
	generate_start_node(warthog::search::search_problem_instance* pi) override;

	warthog::search::search_node*
	generate_target_node(
	    warthog::search::search_problem_instance* pi) override;
};

template<typename JpsJump>
void
jps_expansion_policy<JpsJump>::expand(
    warthog::search::search_node* current,
    warthog::search::search_problem_instance* instance)
{
	reset();

	
}

template<typename JpsJump>
warthog::search::search_node*
jps_expansion_policy<JpsJump>::generate_start_node(
    warthog::search::search_problem_instance* pi)
{
	uint32_t max_id = map_->width() * map_->height();
	if(static_cast<uint32_t>(pi->start_) >= max_id) { return nullptr; }
	pad_id padded_id = pad_id(pi->start_);
	if(map_->get_label(padded_id) == 0) { return nullptr; }
	target_id_ = grid_id(pi->target_);
	uint32_t x, y;
	rmap_.map().to_padded_xy(target_id_, x, y);
	target_loc_.x = static_cast<uint16_t>(x);
	target_loc_.y = static_cast<uint16_t>(y);
	return generate(padded_id);
}

template<typename JpsJump>
warthog::search::search_node*
jps_expansion_policy<JpsJump>::generate_target_node(
    warthog::search::search_problem_instance* pi)
{
	uint32_t max_id = map_->width() * map_->height();
	if(static_cast<uint32_t>(pi->target_) >= max_id) { return nullptr; }
	pad_id padded_id = pad_id(pi->target_);
	if(map_->get_label(padded_id) == 0) { return nullptr; }
	return generate(padded_id);
}

} // namespace jps::search

#endif // ANYANGLE_SEARCH_ANYA_EXPANSION_POLICY_H
